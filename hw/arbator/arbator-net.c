/*
 * Arbator Platform Framework: host network backend binding.
 *
 * Every arbator machine exposes one "portN" property per panel port.
 * This file resolves those strings into netdev backends and attaches
 * them to the board endpoints, either an external switch port or a
 * dedicated MAC wired straight to the CPU.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/qapi-commands-net.h"
#include "qapi/visitor.h"
#include "net/net.h"
#include "arbator.h"

/* ===================================================================
 * Machine properties
 * =================================================================== */

static char **arbator_net_port_slot(Object *obj, void *opaque)
{
    return (char **)((char *)obj + (uintptr_t)opaque);
}

static void arbator_net_port_get(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    char **slot = arbator_net_port_slot(obj, opaque);
    char *value = g_strdup(*slot ?: "");

    visit_type_str(v, name, &value, errp);
    g_free(value);
}

static void arbator_net_port_set(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    char **slot = arbator_net_port_slot(obj, opaque);
    char *value;

    if (!visit_type_str(v, name, &value, errp)) {
        return;
    }

    g_free(*slot);
    *slot = value;
}

void arbator_net_add_port_properties(ObjectClass *oc, ptrdiff_t ports_offset)
{
    for (unsigned int i = 0; i < ARBATOR_NET_MAX_PORTS; i++) {
        g_autofree char *name = g_strdup_printf("port%u", i + 1);
        void *opaque = (void *)(uintptr_t)(ports_offset +
                                           i * (ptrdiff_t)sizeof(char *));

        object_class_property_add(oc, name, "string", &str_type_info,
                                  arbator_net_port_get,
                                  arbator_net_port_set, NULL, opaque);
        object_class_property_set_description(oc, name,
                                              "Host backend for panel port N "
                                              "(tap name, tap:<name>, user, "
                                              "or id:<netdev>)");
    }
}

/* ===================================================================
 * Backend creation
 * =================================================================== */

/*
 * Create a netdev from a port spec, or resolve a reference to an
 * existing one.  Returns NULL on failure.
 */
static NetClientState *arbator_net_backend(const char *spec, unsigned int idx,
                                           Error **errp)
{
    g_autofree char *id = g_strdup_printf("arbator-port%u", idx + 1);
    Netdev *netdev;

    if (g_str_equal(spec, "none")) {
        error_setg(errp, "port%u=none is not supported; leave the property "
                   "unset to keep the port unconnected", idx + 1);
        return NULL;
    }

    if (g_str_equal(spec, "user")) {
#ifdef CONFIG_SLIRP
        netdev = g_new0(Netdev, 1);
        netdev->id = g_strdup(id);
        netdev->type = NET_CLIENT_DRIVER_USER;

        qmp_netdev_add(netdev, errp);
        qapi_free_Netdev(netdev);
        return *errp ? NULL : qemu_find_netdev(id);
#else
        error_setg(errp, "port%u=user: SLIRP support is not compiled in",
                   idx + 1);
        return NULL;
#endif
    }

    if (g_str_has_prefix(spec, "id:")) {
        const char *ref = spec + strlen("id:");
        NetClientState *nc = ref[0] ? qemu_find_netdev(ref) : NULL;

        if (!nc) {
            error_setg(errp, "port%u=%s: no netdev with that id",
                       idx + 1, spec);
        }
        return nc;
    }

    {
        const char *ifname = spec;

        if (g_str_has_prefix(spec, "tap:")) {
            ifname = spec + strlen("tap:");
        }

        netdev = g_new0(Netdev, 1);
        netdev->id = g_strdup(id);
        netdev->type = NET_CLIENT_DRIVER_TAP;
        netdev->u.tap.ifname = ifname[0] ? g_strdup(ifname) : NULL;
        netdev->u.tap.script = g_strdup("");
        netdev->u.tap.downscript = g_strdup("");

        qmp_netdev_add(netdev, errp);
        qapi_free_Netdev(netdev);
        if (*errp) {
            error_append_hint(errp, "port%u=%s creates a new tap device; "
                              "use port%u=id:<netdev> to attach an existing "
                              "-netdev\n", idx + 1, spec, idx + 1);
            return NULL;
        }
        return qemu_find_netdev(id);
    }
}

static const char *arbator_net_backend_desc(const char *spec)
{
    if (g_str_equal(spec, "user")) {
        return "user";
    }
    return g_str_has_prefix(spec, "id:") ? "netdev" : "tap";
}

/* ===================================================================
 * Binding
 * =================================================================== */

static bool arbator_net_endpoint_attach(const ArbatorNetEndpoint *ep,
                                        NetClientState *nc, Error **errp)
{
    switch (ep->kind) {
    case ARBATOR_NET_ENDPOINT_SWITCH:
        if (!ep->core || ep->port >= ep->core->num_ports) {
            error_setg(errp, "switch has no port %u", ep->port);
            return false;
        }
        ep->core->ports[ep->port].nic_conf.peers.ncs[0] = nc;
        ep->core->ports[ep->port].nic_conf.peers.queues = 1;
        return true;

    case ARBATOR_NET_ENDPOINT_DIRECT:
        return ep->attach(ep->opaque, nc, errp);
    }

    g_assert_not_reached();
}

bool arbator_net_bind(const ArbatorNetPorts *ports,
                      const ArbatorNetEndpoint *endpoints,
                      unsigned int n_endpoints, Error **errp)
{
    NetClientState *backend[ARBATOR_NET_MAX_PORTS] = { NULL };
    Error *err = NULL;
    NetClientState *nc;

    if (n_endpoints > ARBATOR_NET_MAX_PORTS) {
        error_setg(errp, "%u network endpoints exceed port%u",
                   n_endpoints, ARBATOR_NET_MAX_PORTS);
        return false;
    }

    for (unsigned int i = 0; i < ARBATOR_NET_MAX_PORTS; i++) {
        const char *spec = ports->spec[i];

        if (!spec) {
            continue;
        }
        if (i >= n_endpoints) {
            if (n_endpoints == 0) {
                error_setg(&err, "this board has no host network port, "
                           "but port%u was set", i + 1);
            } else {
                error_setg(&err, "port%u is not a port of this board "
                           "(valid: port1..port%u)", i + 1, n_endpoints);
            }
            break;
        }

        nc = arbator_net_backend(spec, i, &err);
        if (!nc) {
            break;
        }
        if (nc->peer) {
            error_setg(&err, "netdev '%s' is already in use", nc->name);
            break;
        }
        for (unsigned int j = 0; j < ARBATOR_NET_MAX_PORTS; j++) {
            if (backend[j] == nc) {
                error_setg(&err, "netdev '%s' is attached to more than one "
                           "port", nc->name);
                break;
            }
        }
        if (err) {
            break;
        }

        if (!arbator_net_endpoint_attach(&endpoints[i], nc, &err)) {
            break;
        }
        backend[i] = nc;
    }

    if (err) {
        error_propagate(errp, err);
        return false;
    }

    /* Report the result in ascending panel order. */
    for (unsigned int i = 0; i < n_endpoints; i++) {
        if (backend[i]) {
            info_report("arbator-net: port%u <- %s '%s'", i + 1,
                        arbator_net_backend_desc(ports->spec[i]),
                        backend[i]->name);
        }
    }

    /* Ports without a backend: one line, in ascending panel order. */
    {
        g_autoptr(GString) missing = g_string_new(NULL);

        for (unsigned int i = 0; i < n_endpoints; i++) {
            if (backend[i]) {
                continue;
            }
            if (missing->len) {
                g_string_append(missing, ", ");
            }
            g_string_append_printf(missing, "port%u", i + 1);
        }
        if (missing->len) {
            info_report("arbator-net: %s: unconnected", missing->str);
        }
    }

    /* Point out netdevs that no port picked up: the backend topology is
     * explicit, so a forgotten mapping is otherwise silent. */
    QTAILQ_FOREACH(nc, &net_clients, next) {
        bool referenced = false;

        if (!n_endpoints ||
            nc->info->type == NET_CLIENT_DRIVER_NIC ||
            nc->info->type == NET_CLIENT_DRIVER_HUBPORT ||
            !nc->is_netdev || nc->peer || nc->name[0] == '#') {
            continue;
        }
        for (unsigned int i = 0; i < ARBATOR_NET_MAX_PORTS; i++) {
            if (backend[i] == nc) {
                referenced = true;
                break;
            }
        }
        if (!referenced) {
            warn_report("netdev '%s' is not attached to any arbator port",
                        nc->name);
            warn_report("  use -M ...,portN=id:%s to attach it", nc->name);
        }
    }

    return true;
}
