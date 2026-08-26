mips_ss.add(when: 'CONFIG_ARBATOR_MIPS', if_true: files('arbator.c',
                                                        'arbator_ath79.c',
                                                        'rtl.c'))
mips_ss.add(when: ['CONFIG_ARBATOR_MIPS', fdt],
            if_true: files('octeon.c',
                           'octeon-mio.c',
                           'octeon-ciu.c',
                           'octeon-mdio.c',
                           'octeon-boot.c',
                           'octeon-bootinfo.c',
                           'octeon-flashboot.c',
                           'octeon-cvmseg.c',
                           'octeon-misc.c'))
