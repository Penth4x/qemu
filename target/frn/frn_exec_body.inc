/* Body of the FR instruction executor, included twice by op_helper.c: as frn_exec_insn (FRN_EXEC_JIT 0, the
 * default path - token-for-token the original function) and as frn_exec_insn_jit (FRN_EXEC_JIT 1, used only
 * under FRN_JIT=1).  The JIT copy omits the diagnostic per-instruction hooks (their knobs force the full loop,
 * see frn_lean_knobs) and enters the opcode chain through a 256-entry computed-goto table instead of walking
 * it from the top: frn_exec_jt[top byte] is the first chain entry whose condition can hold for that byte, so
 * every entry it skips is one whose (pure, word-only) condition is false - the same entry executes as in the
 * default walk.  The table is generated from this file by frn-perf/gen_exec_jt.py; every chain entry is
 * marked FRN_JL(n), which is a label only in the JIT copy.  One copy of every instruction's semantics. */
#if FRN_EXEC_JIT
#include "frn_exec_jt.inc"
#endif
    uint32_t pc = env->pc;
#if !FRN_EXEC_JIT
    comp_fh_note(env, pc);
    main_fh_note(env, pc);
#endif
    const uint8_t *fh = frn_host(env, pc, 2);                                       /* fetch: RAM fast path */
    uint32_t w = fh ? (uint32_t)(fh[0] << 8 | fh[1]) : IFETCH(rd16(env, pc));
    uint32_t pending = env->delay_armed ? env->delay_pc : 0xffffffffu;
    int had_pending = env->delay_armed;
    env->delay_armed = 0;

    uint32_t hi8 = (w >> 8) & 0xff;
    uint32_t hi4 = (w >> 12) & 0xf;
    uint32_t t12 = (w >> 4) & 0xfff;
    int ri = w & 0xf;
    int rj = (w >> 4) & 0xf;
    uint32_t xc = (w >> 4) & 0xf;
    uint32_t td = w & 0xff;
    uint32_t op = hi8;

    env->pc = pc + 2;   /* default advance; overridden by transfers */
#if !FRN_EXEC_JIT   /* diagnostic per-instruction hooks: their knobs force the full loop under FRN_JIT */

    /* FRN_ICALL_LO/HI=hex: log indirect calls (op 0x97 = call @AR_R(ri)) over a PC
     * window, flagging targets that are null/garbage/non-ROM — a broken vtable
     * dispatch (object field uninitialized in the emulator) is the likely gate. */
    if (op == 0x97) {
        static int ic=0; static uint32_t lo=0,hi=0;
        if (!ic){ic=1; const char*l=getenv("FRN_ICALL_LO");const char*h=getenv("FRN_ICALL_HI");
            if(l)lo=(uint32_t)strtoul(l,NULL,16);
            if(h)hi=(uint32_t)strtoul(h,NULL,16);}
        if (lo && pc>=lo && pc<hi){
            uint32_t tgt=env->regs[ri];
            int bad = !(tgt>=0x10000000u && tgt<0x10600000u);
            fprintf(frn_tr_out?frn_tr_out:stderr,"[icall] pc=%08x call @r%d=%08x%s\n",
                    pc,ri,tgt, bad?"  <<BAD TARGET":"");
        }
    }

    /* FRN_DISAS_LO/HI=hex: per-instruction trace over a PC window — the real
     * interpreter narrating its own opcode stream, so I can read a function's
     * logic (e.g. act_tsk's bail) without a separate (fallible) disassembler. */
    {
        static int di = 0; static uint32_t dlo = 0, dhi = 0;
        if (!di) { di = 1; const char *l = getenv("FRN_DISAS_LO"); const char *h = getenv("FRN_DISAS_HI");
            if (l) dlo = (uint32_t)strtoul(l, NULL, 16);
            if (h) dhi = (uint32_t)strtoul(h, NULL, 16); }
        static int dw=-1; static uint32_t dwval;
        if(dw<0){ const char*s=getenv("FRN_DISAS_WHEN"); dwval=s?strtoul(s,NULL,16):0; dw=dwval?1:0; }
        int dw_ok = !dwval; if(dwval){ for(int _i=0;_i<16;_i++) if(env->regs[_i]==dwval){dw_ok=1;break;} }
        if (dlo && pc >= dlo && pc < dhi && dw_ok) {
            fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[dis] pc=%08x w=%04x op=%02x ri=%x(%08x) rj=%x(%08x) td=%02x\n",
                pc, w, op, ri, env->regs[ri], rj, env->regs[rj], td);
            /* FRN_DISAS_REGS=1: also dump the full r0-r15 file (to read a store's base reg etc.) */
            { static int dr=-1; if(dr<0) dr=getenv("FRN_DISAS_REGS")?1:0;
              if(dr){ fprintf(frn_tr_out?frn_tr_out:stderr,"      regs:");
                for(int _i=0;_i<16;_i++) fprintf(frn_tr_out?frn_tr_out:stderr," r%d=%08x",_i,env->regs[_i]);
                fprintf(frn_tr_out?frn_tr_out:stderr,"\n"); } }
        }
    }

    /* FRN_GUARD_LO/HI=hex: trap when execution ENTERS the stock (unpacked-original) code range.
     * Every edge from OUTSIDE the range to INSIDE it is a leak: a vector / rodata fnptr / call site
     * still pointing at the un-relocated original instead of its packed symbol. Firing on the edge
     * (not every in-range instruction) catches ALL mechanisms — call, jmp, reti, fall-through — and
     * names the source PC (and rp) so the offending reference is identifiable. Logs each distinct
     * destination once. FRN_GUARD_ABORT=1 aborts on the first, giving a clean one-leak-per-run
     * worklist for the flat-link migration (goal: zero stock-exec).
     * FRN_GUARD_EXCLUDE=lo:hi[,lo:hi...] : recompiled code LOCATEd at its original address (crt0, the
     * loader entry) is NOT stock — excluded from the range.
     * Edges alone are blind to a run that STARTS in stock (reset entry) and stays there: that shows as
     * one edge however much stock code runs. So every in-range instruction is also COUNTED, and a
     * running total is printed every 2^20 in-range instructions ("[guard] stock-insns=N"), plus each
     * distinct 256-byte stock block the first time it executes ("[guard] STOCK-BLOCK"). */
    {
        static int gi = 0; static uint32_t glo = 0, ghi = 0; static int gabort = 0;
        static uint32_t gprev = 0; static uint32_t gseen[1024]; static int gseen_n = 0;
        static uint32_t gx_lo[16], gx_hi[16]; static int gx_n = 0;
        static uint64_t gcount = 0; static uint8_t *gblk = NULL;
        if (!gi) { gi = 1; const char *l = getenv("FRN_GUARD_LO"); const char *h = getenv("FRN_GUARD_HI");
            if (l) glo = (uint32_t)strtoul(l, NULL, 16);
            if (h) ghi = (uint32_t)strtoul(h, NULL, 16);
            gabort = getenv("FRN_GUARD_ABORT") ? 1 : 0;
            const char *x = getenv("FRN_GUARD_EXCLUDE");
            while (x && *x && gx_n < 16) { char *e; gx_lo[gx_n] = strtoul(x, &e, 16);
                if (*e != ':') break;
                gx_hi[gx_n] = strtoul(e + 1, &e, 16); gx_n++;
                if (*e != ',') break;
                x = e + 1; }
            if (glo && ghi > glo) gblk = calloc(((ghi - glo) >> 8) + 1, 1); }
        int in = glo && pc >= glo && pc < ghi, pin = glo && gprev >= glo && gprev < ghi;
        for (int k = 0; k < gx_n; k++) { if (pc >= gx_lo[k] && pc < gx_hi[k]) in = 0;
                                         if (gprev >= gx_lo[k] && gprev < gx_hi[k]) pin = 0; }
        if (in) {
            gcount++;
            if ((gcount & 0xfffff) == 0)
                fprintf(frn_tr_out ? frn_tr_out : stderr, "[guard] stock-insns=%llu\n", (unsigned long long)gcount);
            if (gblk) { uint32_t b = (pc - glo) >> 8;
                if (!gblk[b]) { gblk[b] = 1; fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[guard] STOCK-BLOCK %08x (first pc=%08x)\n", glo + (b << 8), pc); } }
        }
        if (in && !pin) {
            int f = 0; for (int k = 0; k < gseen_n; k++) if (gseen[k] == pc) { f = 1; break; }
            if (!f) { if (gseen_n < 1024) gseen[gseen_n++] = pc;
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[guard] STOCK-EXEC pc=%08x <- src=%08x rp=%08x\n", pc, gprev, env->rp);
                if (gabort) { fprintf(stderr, "[guard] abort on first stock-exec leak (pc=%08x src=%08x)\n", pc, gprev); abort(); } }
        }
        gprev = pc;
    }

#endif
    do {
#if FRN_EXEC_JIT
    goto *frn_exec_jt[op];   /* first chain entry that can match this top byte (frn_exec_jt.inc) */
#endif
    /* ---- full-word opcodes ---- */
FRN_JL(0)     if (w == 0x9720 || w == 0x9F20) { frn_ui_init(); frn_ui_pop(env); }
FRN_JL(1)     if (w == 0x9720) { frn_badpc_check(env, env->rp, "ret"); frn_cc_check(env, env->rp, "ret"); etr_pend(2, env->rp, 0); env->pc = env->rp; break; }                 /* ret */
FRN_JL(2)     if (w == 0x9F20) { frn_badpc_check(env, env->rp, "ret:d"); frn_cc_check(env, env->rp, "ret:d"); etr_pend(2, env->rp, 0); go(env, env->rp, 1); break; }             /* ret:D */
FRN_JL(3)     if (w == 0x9730) {                                             /* reti */
        /* no codecheck: reti returns to the INTERRUPTED pc (an arbitrary instruction boundary
         * mid-function), which is neither a function entry nor a return site. But a reti to a
         * NULL/wild ptr (corrupted interrupt frame) IS a defect — frn_badpc_check catches it. */
        uint32_t ptr = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + (4));
        uint32_t ps = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + (4));
        frn_badpc_check(env, ptr, "reti");
        if (etr_on > 0) { etr_ev5(env, 0x22, ptr); if (ar_on > 0) ar_pop(env, 1); }
        if (frn_ft_active && frn_ft_fp) fprintf(frn_ft_fp, "[FTRETI] ->0x%08x\n", ptr);
        unpack_ps(env, ps); env->pc = ptr; break;
    }
FRN_JL(4)     if (w == 0x9FA0) { break; }                                    /* nop */
FRN_JL(5)     if (w == 0x9F90) { AR_W(15, AR_R(14) + 4); AR_W(14, rd32(env, AR_R(15) - 4)); break; } /* leave */
FRN_JL(6)     if (w == 0x0790) { unpack_ps(env, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + (4)); break; }    /* ld @r15+,ps */
FRN_JL(7)     if (w == 0x1790) { push32(env, pack_ps(env)); break; }         /* st ps,@-r15 */
FRN_JL(8)     if (w == 0x9F60) { if (env->cc_z) env->mdl += 1; break; }       /* div3 */
FRN_JL(9)     if (w == 0x9F70) { if (env->d1) env->mdl = -env->mdl; break; }  /* div4s */
FRN_JL(10)     if (w == 0x9F30) { break; }                                    /* u_inte nop */

    /* ---- 12-bit opcodes ---- */
FRN_JL(11)     if (t12 == 0x9F8) { AR_W(ri, IFETCH(rd32(env, pc + 2))); env->pc = pc + 6; break; }    /* ldi:32 */
FRN_JL(12)     if (hi8 == 0x9B) { uint32_t xl = IFETCH(rd16(env, pc + 2)); AR_W(ri, ((xc << 16) | xl) & 0xfffff); env->pc = pc + 4; break; } /* ldi:20 */
    /* no codecheck on jmp @ri: it is a tail-call (function entry) OR a jump-table dispatch (a case
     * target inside the function, not an entry/return-site) — ambiguous without the jump tables. */
FRN_JL(13)     if (t12 == 0x970) { frn_badpc_check(env, AR_R(ri), "jmp");   frn_inplace_check(env, pc, AR_R(ri), "jmp");   env->pc = AR_R(ri); break; }  /* jmp @ri */
FRN_JL(14)     if (t12 == 0x9F0) { frn_badpc_check(env, AR_R(ri), "jmp:d"); frn_inplace_check(env, pc, AR_R(ri), "jmp:d"); go(env, AR_R(ri), 1); break; }/* jmp:D @ri */
FRN_JL(15)     if (t12 == 0x971) {
        if (pc >= 0x10439674 && pc <= 0x104396d0) {
            static uint32_t _vs[16]; static int _vn;
            int f = 0; for (int k = 0; k < _vn; k++) if (_vs[k] == AR_R(ri)) f = 1;
            if (frn_tr_irq && !f && _vn < 16) { _vs[_vn++] = AR_R(ri);
                fprintf(frn_tr_out ? frn_tr_out : stderr, "[task1-vtable] pc=%08x -> method=%08x (obj r4=%08x)\n", pc, AR_R(ri), AR_R(4)); }
        }
        frn_inplace_check(env, pc, AR_R(ri), "call");
        frn_cc_check(env, AR_R(ri), "call"); do_call(env, frn_steer_call(pc, AR_R(ri)), pc + 2, 0); break;
    }   /* call @ri */
FRN_JL(16)     if (t12 == 0x9F1) { frn_inplace_check(env, pc, AR_R(ri), "call:d"); frn_cc_check(env, AR_R(ri), "call:d"); do_call(env, frn_steer_call(pc, AR_R(ri)), pc + 4, 1); break; }   /* call:D @ri */
FRN_JL(17)     if (t12 == 0x070) { env->regs[ri] = rd32(env, AR_R(15)); if (ri != 15) AR_W(15, AR_R(15) + (4)); break; }   /* restore */ /* ld @r15+,ri */
FRN_JL(18)     if (t12 == 0x078) { set_sr(env, ri, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + (4)); break; }  /* ld @r15+,Rs */
FRN_JL(19)     if (t12 == 0x170) { push32(env, env->regs[ri]); break; }   /* save: not an argument use */               /* st ri,@-r15 */
FRN_JL(20)     if (t12 == 0x178) { push32(env, get_sr(env, ri)); break; }     /* st Rs,@-r15 */
FRN_JL(21)     if (t12 == 0x171) { AR_W(ri, pack_ps(env)); break; }             /* mov ps,ri */
FRN_JL(22)     if (t12 == 0x071) { unpack_ps(env, AR_R(ri)); break; }            /* mov ri,ps */
FRN_JL(23)     if (t12 == 0x974) { env->d0 = s32(env->mdl) < 0; env->d1 = env->d0 ^ (s32(AR_R(ri)) < 0); env->mdh = env->d0 ? 0xffffffffu : 0; break; } /* div0s */
FRN_JL(24)     if (t12 == 0x975) { env->d0 = 0; env->d1 = 0; env->mdh = 0; break; }   /* div0u */
FRN_JL(25)     if (t12 == 0x976) { div1_op(env, AR_R(ri)); break; }           /* div1 */
FRN_JL(26)     if (t12 == 0x977) { div2_op(env, AR_R(ri)); break; }           /* div2 */
FRN_JL(27)     if (t12 == 0x978) { AR_W(ri, sext(AR_R(ri), 8)); break; }           /* extsb */
FRN_JL(28)     if (t12 == 0x979) { AR_W(ri, AR_R(ri) & 0xff); break; }             /* extub */
FRN_JL(29)     if (t12 == 0x97A) { AR_W(ri, sext(AR_R(ri), 16)); break; }          /* extsh */
FRN_JL(30)     if (t12 == 0x97B) { AR_W(ri, AR_R(ri) & 0xffff); break; }           /* extuh */
FRN_JL(31)     if (t12 == 0x97C) { int i; uint32_t v = AR_R(ri); AR_W(ri, 32); for (i = 0; i < 32; i++) if (!(v & (0x80000000u >> i))) { AR_W(ri, i); break; } break; } /* srch0 */
FRN_JL(32)     if (t12 == 0x97D) { int i; uint32_t v = AR_R(ri); AR_W(ri, 32); for (i = 0; i < 32; i++) if (v & (0x80000000u >> i)) { AR_W(ri, i); break; } break; }  /* srch1 */

    /* ---- branch family (hi4 E/F) ---- */
FRN_JL(33)     if (hi4 == 0xE || hi4 == 0xF) {
        int op_b = (w >> 8) & 0xf;
        int32_t disp = (td & 0x80) ? (int32_t)td - 0x100 : (int32_t)td;
        uint32_t target = pc + 2 + disp * 2;
        int take = op_b == 0 || (op_b != 1 && cond(env, op_b));
        if (op_b >= 2) { frn_steer_branch(pc, take, &take); fb_record(pc, target, take); }
        if (take) {
            if (hi4 == 0xE) env->pc = target;
            else go(env, target, 1);
        }
        break;
    }

    /* ---- arithmetic (hi8) ---- */
FRN_JL(34)     if (op == 0xA6) { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = carry32(a, b); env->cc_v = scarry32(a, b); AR_W(ri, a + b); resflags(env, AR_R(ri), 32); break; }
FRN_JL(35)     if (op == 0xA4) { uint32_t a = AR_R(ri); env->cc_c = carry32(a, xc); env->cc_v = scarry32(a, xc); AR_W(ri, a + xc); resflags(env, AR_R(ri), 32); break; }
FRN_JL(36)     if (op == 0xA5) { uint32_t nx = (uint32_t)(-16 + (int)xc); uint32_t a = AR_R(ri); env->cc_c = carry32(a, nx); env->cc_v = scarry32(a, nx); AR_W(ri, a + nx); resflags(env, AR_R(ri), 32); break; }
FRN_JL(37)     if (op == 0xA7) { AR_W(ri, addc_op(env, AR_R(ri), AR_R(rj))); resflags(env, AR_R(ri), 32); break; }
FRN_JL(38)     if (op == 0xA2) { AR_W(ri, AR_R(ri) + AR_R(rj)); break; }
FRN_JL(39)     if (op == 0xA0) { AR_W(ri, AR_R(ri) + xc); break; }
FRN_JL(40)     if (op == 0xA1) { AR_W(ri, AR_R(ri) + (uint32_t)(-16 + (int)xc)); break; }
FRN_JL(41)     if (op == 0xAC) { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = (a < b); env->cc_v = sborrow32(a, b); AR_W(ri, a - b); resflags(env, AR_R(ri), 32); break; }
FRN_JL(42)     if (op == 0xAD) { AR_W(ri, subc_op(env, AR_R(ri), AR_R(rj))); resflags(env, AR_R(ri), 32); break; }
FRN_JL(43)     if (op == 0xAE) { AR_W(ri, AR_R(ri) - AR_R(rj)); break; }
FRN_JL(44)     if (op == 0xAA) { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = (a < b); env->cc_v = sborrow32(a, b); resflags(env, a - b, 32); break; }
FRN_JL(45)     if (op == 0xA8) { uint32_t a = AR_R(ri); env->cc_c = (a < xc); env->cc_v = sborrow32(a, xc); resflags(env, a - xc, 32); break; }
FRN_JL(46)     if (op == 0xA9) { uint32_t nx = (uint32_t)(-16 + (int)xc), a = AR_R(ri); env->cc_c = (a < nx); env->cc_v = sborrow32(a, nx); resflags(env, a - nx, 32); break; }

    /* ---- logic ---- */
FRN_JL(47)     if (op == 0x82) { AR_W(ri, AR_R(ri) & AR_R(rj)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(48)     if (op == 0x84) { uint32_t v = rd32(env, AR_R(ri)) & AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
FRN_JL(49)     if (op == 0x85) { uint32_t v = (rd16(env, AR_R(ri)) & AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
FRN_JL(50)     if (op == 0x86) { uint32_t v = (rd8(env, AR_R(ri)) & AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }
FRN_JL(51)     if (op == 0x92) { AR_W(ri, AR_R(ri) | AR_R(rj)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(52)     if (op == 0x94) { uint32_t v = rd32(env, AR_R(ri)) | AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
FRN_JL(53)     if (op == 0x95) { uint32_t v = (rd16(env, AR_R(ri)) | AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
FRN_JL(54)     if (op == 0x96) { uint32_t v = (rd8(env, AR_R(ri)) | AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }
FRN_JL(55)     if (op == 0x9A) { AR_W(ri, AR_R(ri) ^ AR_R(rj)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(56)     if (op == 0x9C) { uint32_t v = rd32(env, AR_R(ri)) ^ AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
FRN_JL(57)     if (op == 0x9D) { uint32_t v = (rd16(env, AR_R(ri)) ^ AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
FRN_JL(58)     if (op == 0x9E) { uint32_t v = (rd8(env, AR_R(ri)) ^ AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }

    /* ---- bit ops on memory ---- */
FRN_JL(59)     if (op == 0x80) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t & (xc + 0xf0)); break; }
FRN_JL(60)     if (op == 0x81) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t & ((xc << 4) + 0x0f)); break; }
FRN_JL(61)     if (op == 0x90) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t | (xc & 0x0f)); break; }
FRN_JL(62)     if (op == 0x91) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t | ((xc << 4) & 0xf0)); break; }
FRN_JL(63)     if (op == 0x98) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), (xc ^ t) & 0xff); break; }
FRN_JL(64)     if (op == 0x99) { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), ((xc << 4) ^ t) & 0xff); break; }
FRN_JL(65)     if (op == 0x88) { uint32_t t = rd8(env, AR_R(ri)); resflags(env, (xc & t) & 0x0f, 8); break; }
FRN_JL(66)     if (op == 0x89) { uint32_t t = rd8(env, AR_R(ri)); resflags(env, ((xc << 4) & t) & 0xffff, 16); break; }

    /* ---- mul ---- */
FRN_JL(67)     if (op == 0xAF) { int64_t res = (int64_t)s32(AR_R(ri)) * (int64_t)s32(AR_R(rj)); uint64_t u = (uint64_t)res; resflags(env, u, 64); env->mdl = u & M32; env->mdh = (u >> 32) & M32; env->cc_v = (env->mdh != 0 && env->mdh != M32); break; }
FRN_JL(68)     if (op == 0xAB) { uint64_t res = (uint64_t)AR_R(ri) * (uint64_t)AR_R(rj); resflags(env, res, 64); env->mdl = res & M32; env->mdh = (res >> 32) & M32; env->cc_v = (env->mdh != 0); break; }
FRN_JL(69)     if (op == 0xBF) { uint32_t res = (uint32_t)(sext(AR_R(ri), 16) * sext(AR_R(rj), 16)); resflags(env, res, 32); env->mdl = res; break; }
FRN_JL(70)     if (op == 0xBB) { uint32_t res = (AR_R(ri) & 0xffff) * (AR_R(rj) & 0xffff); resflags(env, res, 32); env->mdl = res; break; }

    /* ---- shifts ---- */
FRN_JL(71)     if (op == 0xB6) { int sh = AR_R(rj) & 0x1f; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(72)     if (op == 0xB4) { int sh = xc; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(73)     if (op == 0xB5) { int sh = xc + 16; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
FRN_JL(74)     if (op == 0xB2) { AR_W(ri, lsr_op(env, AR_R(ri), AR_R(rj) & 0x1f)); break; }
FRN_JL(75)     if (op == 0xB0) { AR_W(ri, lsr_op(env, AR_R(ri), xc & 0x1f)); break; }
FRN_JL(76)     if (op == 0xB1) { AR_W(ri, lsr_op(env, AR_R(ri), (xc + 16) & 0x1f)); break; }
FRN_JL(77)     if (op == 0xBA) { AR_W(ri, asr_op(env, AR_R(ri), AR_R(rj) & 0x1f)); break; }
FRN_JL(78)     if (op == 0xB8) { AR_W(ri, asr_op(env, AR_R(ri), xc & 0x1f)); break; }
FRN_JL(79)     if (op == 0xB9) { AR_W(ri, asr_op(env, AR_R(ri), (xc + 16) & 0x1f)); break; }

    /* ---- ldi:8 ---- */
FRN_JL(80)     if (hi4 == 0xC) { AR_W(ri, (w >> 4) & 0xff); break; }

    /* ---- loads ---- */
FRN_JL(81)     if (op == 0x04) { AR_W(ri, rd32(env, AR_R(rj))); break; }
FRN_JL(82)     if (op == 0x00) { AR_W(ri, rd32(env, AR_R(13) + AR_R(rj))); break; }
FRN_JL(83)     if (hi4 == 0x2) { AR_W(ri, rd32(env, AR_R(14) + sx8((w >> 4) & 0xff) * 4)); break; }
FRN_JL(84)     if (op == 0x03) { AR_W(ri, rd32(env, AR_R(15) + xc * 4)); break; }
FRN_JL(85)     if (op == 0x05) { AR_W(ri, rd16(env, AR_R(rj)) & 0xffff); break; }
FRN_JL(86)     if (op == 0x01) { AR_W(ri, rd16(env, AR_R(13) + AR_R(rj)) & 0xffff); break; }
FRN_JL(87)     if (hi4 == 0x4) { AR_W(ri, rd16(env, AR_R(14) + sx8((w >> 4) & 0xff) * 2) & 0xffff); break; }
FRN_JL(88)     if (op == 0x06) { AR_W(ri, rd8(env, AR_R(rj)) & 0xff); break; }
FRN_JL(89)     if (op == 0x02) { AR_W(ri, rd8(env, AR_R(13) + AR_R(rj)) & 0xff); break; }
FRN_JL(90)     if (hi4 == 0x6) { AR_W(ri, rd8(env, AR_R(14) + sx8((w >> 4) & 0xff)) & 0xff); break; }

    /* ---- stores ---- */
FRN_JL(91)     if (op == 0x14) { wr32(env, AR_R(rj), AR_R(ri)); break; }
FRN_JL(92)     if (op == 0x10) { wr32(env, AR_R(13) + AR_R(rj), AR_R(ri)); break; }
FRN_JL(93)     if (hi4 == 0x3) { wr32(env, AR_R(14) + sx8((w >> 4) & 0xff) * 4, AR_R(ri)); break; }
FRN_JL(94)     if (op == 0x13) { wr32(env, AR_R(15) + xc * 4, AR_R(ri)); break; }
FRN_JL(95)     if (op == 0x15) { wr16(env, AR_R(rj), AR_R(ri)); break; }
FRN_JL(96)     if (op == 0x11) { wr16(env, AR_R(13) + AR_R(rj), AR_R(ri)); break; }
FRN_JL(97)     if (hi4 == 0x5) { wr16(env, AR_R(14) + sx8((w >> 4) & 0xff) * 2, AR_R(ri)); break; }
FRN_JL(98)     if (op == 0x16) { wr8(env, AR_R(rj), AR_R(ri)); break; }
FRN_JL(99)     if (op == 0x12) { wr8(env, AR_R(13) + AR_R(rj), AR_R(ri)); break; }
FRN_JL(100)     if (hi4 == 0x7) { wr8(env, AR_R(14) + sx8((w >> 4) & 0xff), AR_R(ri)); break; }

    /* ---- moves ---- */
FRN_JL(101)     if (op == 0x8B) { AR_W(ri, AR_R(rj)); break; }
FRN_JL(102)     if (op == 0xB7) { AR_W(ri, get_sr(env, rj)); break; }
FRN_JL(103)     if (op == 0xB3) { set_sr(env, rj, AR_R(ri)); break; }

    /* ---- call direct ---- */
FRN_JL(104)     if ((w >> 11) == 0x1A) { int32_t d = w & 0x7ff; if (d & 0x400) d -= 0x800; do_call(env, pc + 2 + d * 2, pc + 2, 0); break; }
FRN_JL(105)     if ((w >> 11) == 0x1B) { int32_t d = w & 0x7ff; if (d & 0x400) d -= 0x800; do_call(env, pc + 2 + d * 2, pc + 4, 1); break; }

    /* ---- int #u8 ---- */
FRN_JL(106)     if (op == 0x1F) {
        if (etr_on > 0) etr_ev6(env, 0x24, td, env->regs[12]);
        if (td == 0x40) {   /* DEBUG: log distinct REALOS service routines (r12) */
            static uint32_t _seen[128]; static int _ns;
            uint32_t svc = env->regs[12];
            int f = 0;
            for (int k = 0; k < _ns; k++) if (_seen[k] == svc) { f = 1; break; }
            if (frn_tr_irq && !f && _ns < 128) {
                _seen[_ns++] = svc;
                fprintf(frn_tr_out ? frn_tr_out : stderr, "[int40] service r12=%08x  r4=%08x r5=%08x  pc=%08x  vec=%08x\n",
                        svc, env->regs[4], env->regs[5], pc, rd32(env, env->tbr + 0x3FC - (td * 4)));
            }
            /* FRN_INT40_SVC=hex (comma list): log EVERY call to those REALOS services
             * with full args r4-r7 + rp = map a specific transaction (e.g. CPUCOM
             * snd_dtq/rcv_dtq). FRN_INT40_SVC=all logs all. */
            static long _if_init; static uint32_t _if[16]; static int _ifn; static int _ifall;
            if (!_if_init) { _if_init = 1; const char *s = getenv("FRN_INT40_SVC");
                if (s && (!strcmp(s,"all")||!strcmp(s,"ALL"))) _ifall = 1;
                while (s && *s && !_ifall && _ifn < 16) { char *e2; unsigned long v = strtoul(s,&e2,16);
                    if (e2==s) break;
                    _if[_ifn++] = (uint32_t)v; s = (*e2==',')?e2+1:e2; } }
            int hit = _ifall;
            for (int k = 0; k < _ifn && !hit; k++) if (_if[k] == svc) hit = 1;
            if (hit) fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[int40*] r12=%08x r4=%08x r5=%08x r6=%08x r7=%08x  pc=%08x rp=%08x\n",
                svc, env->regs[4], env->regs[5], env->regs[6], env->regs[7], pc, env->rp);
            /* FRN_FIX_SETFLG=1: CAUSALITY TEST for the set_flg_obj pattern-drop bug.
             * The recompiled set_flg_obj forwards a dropped pattern (r5) -> set_event_flag_bits
             * (0x10010984) is called with r5=0 (no-op) so flag waiters never wake. With this on,
             * force a non-zero pattern (all bits) so the flags actually set. If the candidate then
             * advances past the deadlock, set_flg_obj is the load-bearing cause (not a benign div). */
            if (td == 0x40 && env->regs[12] == 0x10010984u && env->regs[5] == 0) {
                static int fix = -1; if (fix < 0) fix = getenv("FRN_FIX_SETFLG") ? 1 : 0;
                if (fix) ar_wr(env, 5, 0xffffffffu);
            }
        }
        /* FRN_CPUCOM_ACK=<code hex>: EXPERIMENT. The CPUCOM task blocks in
         * rcv_mbx(id=4, TMO_FEVR) forever (no DSP posts to mailbox 4). When that
         * exact call happens, synthesize a success message instead of letting the
         * kernel primitive block: write msg{+0=next,+4=cmd,+8=code} to scratch,
         * set *r5=msgptr and ercd(r4)=0, and skip the real primitive. Observe
         * whether the firmware then advances to producing menu content. Gated on
         * the forever-timeout so normal polling receives are untouched. */
        if (td == 0x40 && env->regs[12] == 0x100111b0u) {
            static long ck_init = 0; static uint32_t ck_code = 0; static int ck_mbx = 4;
            static long ck_max = 0, ck_n = 0;
            if (!ck_init) { ck_init = 1;
                const char *c = getenv("FRN_CPUCOM_ACK"); if (c) ck_code = (uint32_t)strtoul(c, NULL, 16);
                const char *m = getenv("FRN_CPUCOM_ACK_MBX"); if (m) ck_mbx = (int)strtol(m, NULL, 0);
                const char *x = getenv("FRN_CPUCOM_ACK_N"); ck_max = x ? strtol(x, NULL, 0) : 32; }
            if (ck_code && env->regs[4] == (uint32_t)ck_mbx &&
                env->regs[6] == 0xffffffffu && (ck_max == 0 || ck_n < ck_max)) {
                uint32_t msg = 0x8ff00200u + (uint32_t)((ck_n & 7) * 0x40);
                wr32(env, msg + 0, 0);            /* next ptr */
                wr32(env, msg + 4, 0x04);         /* cmd */
                /* code field at +8 is read byte-wise and reassembled LITTLE-endian
                 * by 0x104598e8, so store it byte-swapped vs the BE wr32. */
                wr32(env, msg + 8, __builtin_bswap32(ck_code));  /* response Code (LE) */
                wr32(env, msg + 0xc, 0);
                wr32(env, msg + 0x10, 0);
                wr32(env, env->regs[5], msg);     /* *param_2 = msgptr */
                ar_wr(env, 4, 0);                 /* ercd = E_OK */
                if (frn_tr_irq || getenv("FRN_CPUCOM_ACK_LOG"))
                    fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[cpucom-ack #%ld] rcv_mbx(%d) -> synth msg 0x%08x code=0x%08x  pc=%08x\n",
                        ck_n, ck_mbx, msg, ck_code, pc);
                ck_n++;
                env->pc = pc + 2;                 /* skip the real primitive */
                break;
            }
        }
        uint32_t ea = env->tbr + 0x3FC - (td * 4);
        uint32_t vec = rd32(env, ea);
        if (vec >= env->code_lo && vec < env->code_hi) {
            uint32_t saved_ps = pack_ps(env);  /* FR: save pre-trap PS (user S=1) BEFORE entering system mode */
            set_sflag(env, 0);
            push32(env, saved_ps);
            push32(env, pc + 2);
            env->i_flag = 0;
            env->pc = vec;
        } else {
            set_sflag(env, 0);
            env->i_flag = 0;
        }
        break;
    }

    /* ---- dmov (implicit r13) ---- */
FRN_JL(107)     if (op == 0x08) { AR_W(13, rd32(env, td * 4)); break; }
FRN_JL(108)     if (op == 0x18) { wr32(env, td * 4, AR_R(13)); break; }
FRN_JL(109)     if (op == 0x0C) { wr32(env, AR_R(13), rd32(env, td * 4)); AR_W(13, AR_R(13) + (4)); break; }
FRN_JL(110)     if (op == 0x1C) { wr32(env, td * 4, rd32(env, AR_R(13))); AR_W(13, AR_R(13) + (4)); break; }
FRN_JL(111)     if (op == 0x0B) { AR_W(15, AR_R(15) - (4)); wr32(env, AR_R(15), rd32(env, td * 4)); break; }
FRN_JL(112)     if (op == 0x1B) { wr32(env, td * 4, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + (4)); break; }
FRN_JL(113)     if (op == 0x09) { AR_W(13, rd16(env, td * 2)); break; }
FRN_JL(114)     if (op == 0x19) { wr16(env, td * 2, AR_R(13)); break; }
FRN_JL(115)     if (op == 0x0D) { wr16(env, AR_R(13), rd16(env, td * 2)); AR_W(13, AR_R(13) + (2)); break; }
FRN_JL(116)     if (op == 0x1D) { wr16(env, td * 2, rd16(env, AR_R(13))); AR_W(13, AR_R(13) + (2)); break; }
FRN_JL(117)     if (op == 0x0A) { AR_W(13, rd8(env, td)); break; }
FRN_JL(118)     if (op == 0x1A) { wr8(env, td, AR_R(13)); break; }
FRN_JL(119)     if (op == 0x0E) { wr8(env, AR_R(13), rd8(env, td)); AR_W(13, AR_R(13) + (1)); break; }
FRN_JL(120)     if (op == 0x1E) { wr8(env, td, rd8(env, AR_R(13))); AR_W(13, AR_R(13) + (1)); break; }

    /* ---- misc ---- */
FRN_JL(121)     if (op == 0x83) { unpack_ccr(env, pack_ccr(env) & td); break; }
FRN_JL(122)     if (op == 0x93) { unpack_ccr(env, pack_ccr(env) | td); break; }
FRN_JL(123)     if (op == 0x87) { env->ilm = td & 0x1f; break; }
FRN_JL(124)     if (op == 0xA3) { AR_W(15, AR_R(15) + sx8(td) * 4); break; }
FRN_JL(125)     if (op == 0x8A) { uint32_t tmp = AR_R(ri) & 0xff; AR_W(ri, rd8(env, AR_R(rj)) & 0xff); wr8(env, AR_R(rj), tmp); break; }

    /* ---- ldm/stm/enter ---- */
FRN_JL(126)     if (op == 0x8C) { for (int reg = 0; reg < 8; reg++) if (td & (1 << reg)) { env->regs[reg] = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + (4)); } break; }   /* ldm0: restore */
FRN_JL(127)     if (op == 0x8D) { for (int reg = 8; reg < 16; reg++) if (td & (1 << (reg - 8))) { AR_W(reg, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + (4)); } break; }
FRN_JL(128)     if (op == 0x8E) { for (int reg = 7; reg >= 0; reg--) if (td & (1 << (7 - reg))) { AR_W(15, AR_R(15) - (4)); wr32(env, AR_R(15), env->regs[reg]); } break; }   /* stm0: save */
FRN_JL(129)     if (op == 0x8F) { for (int reg = 15; reg > 7; reg--) if (td & (1 << (15 - reg))) { AR_W(15, AR_R(15) - (4)); wr32(env, AR_R(15), AR_R(reg)); } break; }
FRN_JL(130)     if (op == 0x0F) { uint32_t ea = AR_R(15) - 4; wr32(env, ea, AR_R(14)); AR_W(14, ea); AR_W(15, AR_R(15) - td * 4); break; }

    /* ---- unknown: leave pc advanced by 2 (skeleton tolerance) ---- */
FRN_JL(131)     { static int lu=-1; static long ucnt=0;
      if(lu<0) lu=getenv("FRN_LOG_UNK")?1:0;
      if(lu){ uint32_t uw=IFETCH(rd16(env,pc));
        /* only log in the kernel/scheduler/activation range to cut noise; set FRN_LOG_UNK=all for everything */
        static int all=-1; if(all<0) all=getenv("FRN_LOG_UNK_ALL")?1:0;
        if(all || (pc>=0x1000c000u && pc<=0x10012000u))
          if(ucnt++ < 2000)
            fprintf(frn_tr_out?frn_tr_out:stderr,"[unk] pc=%08x w=%04x\n", pc, uw); } }
    } while (0);

    if (had_pending) {
        env->pc = pending;
    }
