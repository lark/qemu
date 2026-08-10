/*
 *  MIPS emulation helpers for qemu.
 *
 *  Copyright (c) 2004-2005 Jocelyn Mayer
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 *
 */

#include "qemu/osdep.h"
#include "accel/tcg/cpu-loop.h"
#include "accel/tcg/cpu-ldst.h"
#include "cpu.h"
#include "internal.h"
#include "exec/helper-proto.h"
#include "exec/memop.h"
#include "fpu_helper.h"
#include "qemu/crc32c.h"
#include "qemu/timer.h"
#include <zlib.h>

static inline target_ulong bitswap(target_ulong v)
{
    v = ((v >> 1) & (target_ulong)0x5555555555555555ULL) |
              ((v & (target_ulong)0x5555555555555555ULL) << 1);
    v = ((v >> 2) & (target_ulong)0x3333333333333333ULL) |
              ((v & (target_ulong)0x3333333333333333ULL) << 2);
    v = ((v >> 4) & (target_ulong)0x0F0F0F0F0F0F0F0FULL) |
              ((v & (target_ulong)0x0F0F0F0F0F0F0F0FULL) << 4);
    return v;
}

#ifdef TARGET_MIPS64
target_ulong HELPER(dbitswap)(target_ulong rt)
{
    return bitswap(rt);
}
#endif

target_ulong HELPER(bitswap)(target_ulong rt)
{
    return (int32_t)bitswap(rt);
}

target_ulong HELPER(rotx)(target_ulong rs, uint32_t shift, uint32_t shiftx,
                        uint32_t stripe)
{
    int i;
    uint64_t tmp0 = ((uint64_t)rs) << 32 | ((uint64_t)rs & 0xffffffff);
    uint64_t tmp1 = tmp0;
    for (i = 0; i <= 46; i++) {
        int s;
        if (i & 0x8) {
            s = shift;
        } else {
            s = shiftx;
        }

        if (stripe != 0 && !(i & 0x4)) {
            s = ~s;
        }
        if (s & 0x10) {
            if (tmp0 & (1LL << (i + 16))) {
                tmp1 |= 1LL << i;
            } else {
                tmp1 &= ~(1LL << i);
            }
        }
    }

    uint64_t tmp2 = tmp1;
    for (i = 0; i <= 38; i++) {
        int s;
        if (i & 0x4) {
            s = shift;
        } else {
            s = shiftx;
        }

        if (s & 0x8) {
            if (tmp1 & (1LL << (i + 8))) {
                tmp2 |= 1LL << i;
            } else {
                tmp2 &= ~(1LL << i);
            }
        }
    }

    uint64_t tmp3 = tmp2;
    for (i = 0; i <= 34; i++) {
        int s;
        if (i & 0x2) {
            s = shift;
        } else {
            s = shiftx;
        }
        if (s & 0x4) {
            if (tmp2 & (1LL << (i + 4))) {
                tmp3 |= 1LL << i;
            } else {
                tmp3 &= ~(1LL << i);
            }
        }
    }

    uint64_t tmp4 = tmp3;
    for (i = 0; i <= 32; i++) {
        int s;
        if (i & 0x1) {
            s = shift;
        } else {
            s = shiftx;
        }
        if (s & 0x2) {
            if (tmp3 & (1LL << (i + 2))) {
                tmp4 |= 1LL << i;
            } else {
                tmp4 &= ~(1LL << i);
            }
        }
    }

    uint64_t tmp5 = tmp4;
    for (i = 0; i <= 31; i++) {
        int s;
        s = shift;
        if (s & 0x1) {
            if (tmp4 & (1LL << (i + 1))) {
                tmp5 |= 1LL << i;
            } else {
                tmp5 &= ~(1LL << i);
            }
        }
    }

    return (int64_t)(int32_t)(uint32_t)tmp5;
}

/* these crc32 functions are based on target/loongarch/tcg/op_helper.c */
target_ulong HELPER(crc32)(target_ulong val, target_ulong m, uint32_t sz)
{
    uint8_t buf[8];
    target_ulong mask = ((sz * 8) == 64) ?
                        (target_ulong) -1ULL :
                        ((1ULL << (sz * 8)) - 1);

    m &= mask;
    stq_le_p(buf, m);
    return (int32_t) (crc32(val ^ 0xffffffff, buf, sz) ^ 0xffffffff);
}

target_ulong HELPER(crc32c)(target_ulong val, target_ulong m, uint32_t sz)
{
    uint8_t buf[8];
    target_ulong mask = ((sz * 8) == 64) ?
                        (target_ulong) -1ULL :
                        ((1ULL << (sz * 8)) - 1);
    m &= mask;
    stq_le_p(buf, m);
    return (int32_t) (crc32c(val, buf, sz) ^ 0xffffffff);
}

void HELPER(fork)(target_ulong arg1, target_ulong arg2)
{
    /*
     * arg1 = rt, arg2 = rs
     * TODO: store to TC register
     */
}

target_ulong HELPER(yield)(CPUMIPSState *env, target_ulong arg)
{
    target_long arg1 = arg;

    if (arg1 < 0) {
        /* No scheduling policy implemented. */
        if (arg1 != -2) {
            if (env->CP0_VPEControl & (1 << CP0VPECo_YSI) &&
                env->active_tc.CP0_TCStatus & (1 << CP0TCSt_DT)) {
                env->CP0_VPEControl &= ~(0x7 << CP0VPECo_EXCPT);
                env->CP0_VPEControl |= 4 << CP0VPECo_EXCPT;
                do_raise_exception(env, EXCP_THREAD, GETPC());
            }
        }
    } else if (arg1 == 0) {
        if (0) {
            /* TODO: TC underflow */
            env->CP0_VPEControl &= ~(0x7 << CP0VPECo_EXCPT);
            do_raise_exception(env, EXCP_THREAD, GETPC());
        } else {
            /* TODO: Deallocate TC */
        }
    } else if (arg1 > 0) {
        /* Yield qualifier inputs not implemented. */
        env->CP0_VPEControl &= ~(0x7 << CP0VPECo_EXCPT);
        env->CP0_VPEControl |= 2 << CP0VPECo_EXCPT;
        do_raise_exception(env, EXCP_THREAD, GETPC());
    }
    return env->CP0_YQMask;
}

static inline void check_hwrena(CPUMIPSState *env, int reg, uintptr_t pc)
{
    if ((env->hflags & MIPS_HFLAG_CP0) || (env->CP0_HWREna & (1u << reg))) {
        return;
    }
    do_raise_exception(env, EXCP_RI, pc);
}

target_ulong HELPER(rdhwr_cpunum)(CPUMIPSState *env)
{
    check_hwrena(env, 0, GETPC());
    return env->CP0_EBase & 0x3ff;
}

target_ulong HELPER(rdhwr_synci_step)(CPUMIPSState *env)
{
    check_hwrena(env, 1, GETPC());
    return env->SYNCI_Step;
}

target_ulong HELPER(rdhwr_cc)(CPUMIPSState *env)
{
    check_hwrena(env, 2, GETPC());
#ifdef CONFIG_USER_ONLY
    return env->CP0_Count;
#else
    return (int32_t)cpu_mips_get_count(env);
#endif
}

target_ulong HELPER(rdhwr_ccres)(CPUMIPSState *env)
{
    check_hwrena(env, 3, GETPC());
    return env->CCRes;
}

target_ulong HELPER(rdhwr_performance)(CPUMIPSState *env)
{
    check_hwrena(env, 4, GETPC());
    return env->CP0_Performance0;
}

target_ulong HELPER(rdhwr_xnp)(CPUMIPSState *env)
{
    check_hwrena(env, 5, GETPC());
    return (env->CP0_Config5 >> CP0C5_XNP) & 1;
}

target_ulong HELPER(rdhwr_chord)(CPUMIPSState *env)
{
    check_hwrena(env, 30, GETPC());
    return env->octeon_crypto.chord;
}

target_ulong HELPER(rdhwr_cvmcount)(CPUMIPSState *env)
{
    check_hwrena(env, 31, GETPC());
#ifdef CONFIG_USER_ONLY
    return cpu_get_host_ticks();
#else
    return (uint32_t)cpu_mips_get_count(env);
#endif
}

target_ulong HELPER(rdhwr_cvmcount30)(CPUMIPSState *env)
{
    check_hwrena(env, 30, GETPC());
#ifdef CONFIG_USER_ONLY
    return cpu_get_host_ticks();
#else
    return cpu_mips_get_cvmcount(env);
#endif
}

void HELPER(pmon)(CPUMIPSState *env, int function)
{
    function /= 2;
    switch (function) {
    case 2: /* TODO: char inbyte(int waitflag); */
        if (env->active_tc.gpr[4] == 0) {
            env->active_tc.gpr[2] = -1;
        }
        /* Fall through */
    case 11: /* TODO: char inbyte (void); */
        env->active_tc.gpr[2] = -1;
        break;
    case 3:
    case 12:
        printf("%c", (char)(env->active_tc.gpr[4] & 0xFF));
        break;
    case 17:
        break;
    case 158:
        {
            unsigned char *fmt = (void *)(uintptr_t)env->active_tc.gpr[4];
            printf("%s", fmt);
        }
        break;
    }
}

#ifdef TARGET_MIPS64
target_ulong HELPER(lcsr_cpucfg)(CPUMIPSState *env, target_ulong rs)
{
    switch (rs) {
    case 0:
        return env->CP0_PRid;
    case 1:
        return env->lcsr_cpucfg1;
    case 2:
        return env->lcsr_cpucfg2;
    default:
        return 0;
    }
}
#endif

#if !defined(CONFIG_USER_ONLY)

void mips_cpu_do_unaligned_access(CPUState *cs, vaddr addr,
                                  MMUAccessType access_type,
                                  int mmu_idx, uintptr_t retaddr)
{
    CPUMIPSState *env = cpu_env(cs);
    int error_code = 0;
    int excp;
    vaddr pc;
    uint32_t insn, opcode, rt_reg;
    int is_store, mem_size, i;
    uint64_t rt_val, value = 0;
    bool be = TARGET_BIG_ENDIAN;

    if (!(env->hflags & MIPS_HFLAG_DM)) {
        env->CP0_BadVAddr = addr;
    }

    if (access_type == MMU_INST_FETCH) {
        excp = EXCP_AdEL;
        error_code |= EXCP_INST_NOTAVAIL;
        goto raise_excp;
    }

    /* Octeon performs unaligned loads and stores in hardware. */
    if (!(env->insn_flags & INSN_OCTEON)) {
        excp = (access_type == MMU_DATA_STORE) ? EXCP_AdES : EXCP_AdEL;
        goto raise_excp;
    }

    cpu_restore_state(cs, retaddr);
    pc = env->active_tc.PC;
    insn = cpu_ldl_mmu(env, pc,
                       make_memop_idx(MO_TEUL, mmu_idx), retaddr);
    opcode = insn >> 26;
    rt_reg = (insn >> 16) & 0x1f;
    is_store = (access_type == MMU_DATA_STORE);

    switch (opcode) {
    case 0x28: /* sb */
        mem_size = is_store ? 1 : 0;
        break;
    case 0x29: /* sh */
        mem_size = is_store ? 2 : 0;
        break;
    case 0x2b: /* sw */
        mem_size = is_store ? 4 : 0;
        break;
    case 0x3f: /* sd */
        mem_size = is_store ? 8 : 0;
        break;
    case 0x20: /* lb */
    case 0x24: /* lbu */
        mem_size = is_store ? 0 : 1;
        break;
    case 0x21: /* lh */
    case 0x25: /* lhu */
        mem_size = is_store ? 0 : 2;
        break;
    case 0x23: /* lw */
    case 0x27: /* lwu */
        mem_size = is_store ? 0 : 4;
        break;
    case 0x37: /* ld */
        mem_size = is_store ? 0 : 8;
        break;
    default:
        mem_size = 0;
        break;
    }

    if (mem_size == 0) {
        excp = is_store ? EXCP_AdES : EXCP_AdEL;
        goto raise_excp;
    }

    rt_val = env->active_tc.gpr[rt_reg];
    for (i = 0; i < mem_size; i++) {
        vaddr va = addr + i;
        unsigned int shift = be ? (mem_size - 1 - i) : i;

        if (is_store) {
            uint8_t byte = (rt_val >> (8 * shift)) & 0xff;

            cpu_stb_mmuidx_ra(env, va, byte, mmu_idx, retaddr);
        } else {
            uint8_t byte = cpu_ldub_mmuidx_ra(env, va, mmu_idx, retaddr);

            value |= (uint64_t)byte << (8 * shift);
        }
    }

    if (!is_store) {
        switch (opcode) {
        case 0x20: /* lb */
            value = (int64_t)(int8_t)value;
            break;
        case 0x21: /* lh */
            value = (int64_t)(int16_t)value;
            break;
        case 0x23: /* lw */
            value = (int64_t)(int32_t)value;
            break;
        }
        env->active_tc.gpr[rt_reg] = value;
    }

    /* Skip the emulated instruction, honoring a pending branch delay slot. */
    if (env->hflags & MIPS_HFLAG_BMASK) {
        if (env->hflags & (MIPS_HFLAG_B | MIPS_HFLAG_BR)) {
            env->active_tc.PC = env->btarget;
        } else {
            env->active_tc.PC = env->bcond ? env->btarget : pc + 4;
        }
    } else {
        env->active_tc.PC = pc + 4;
    }
    env->hflags &= ~MIPS_HFLAG_BMASK;
    cs->exception_index = -1;
    cpu_loop_exit(cs);

raise_excp:
    do_raise_exception_err(env, excp, error_code, retaddr);
}

void mips_cpu_do_transaction_failed(CPUState *cs, hwaddr physaddr,
                                    vaddr addr, unsigned size,
                                    MMUAccessType access_type,
                                    int mmu_idx, MemTxAttrs attrs,
                                    MemTxResult response, uintptr_t retaddr)
{
    MIPSCPUClass *mcc = MIPS_CPU_GET_CLASS(cs);
    CPUMIPSState *env = cpu_env(cs);

    if (access_type == MMU_INST_FETCH) {
        do_raise_exception(env, EXCP_IBE, retaddr);
    } else if (!mcc->no_data_aborts) {
        do_raise_exception(env, EXCP_DBE, retaddr);
    }
}
#endif /* !CONFIG_USER_ONLY */
