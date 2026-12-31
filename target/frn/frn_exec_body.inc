/* Body of the FR instruction executor, included twice by op_helper.c: as frn_exec_insn (FRN_EXEC_JIT 0, the
 * full diagnostic path) and as frn_exec_insn_jit (FRN_EXEC_JIT 1, used only under FRN_JIT=1 when all
 * diagnostic knobs in frn_lean_knobs are off).  Both copies dispatch via switch(op) (standard C jump table /
 * WASM br_table); the JIT copy additionally omits the diagnostic per-instruction hooks, accesses env->regs[]
 * directly (FRN_ARITY is in frn_lean_knobs), and routes rd/wr through the direct RAM/ROM fast paths. */
    uint32_t pc = env->pc;
#if !FRN_EXEC_JIT
    comp_fh_note(env, pc);
    main_fh_note(env, pc);
#endif
    uint32_t w = frn_ifetch16(env, pc);
    uint32_t pending = env->delay_armed ? env->delay_pc : 0xffffffffu;
    int had_pending = env->delay_armed;
    env->delay_armed = 0;

    uint32_t hi4 = (w >> 12) & 0xf;
    int ri = w & 0xf;
    int rj = (w >> 4) & 0xf;
    uint32_t xc = (w >> 4) & 0xf;
    uint32_t td = w & 0xff;
    uint32_t op = (w >> 8) & 0xff;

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
    switch (op) {
    /* ---- loads ---- */
    case 0x00: AR_W(ri, rd32(env, AR_R(13) + AR_R(rj))); break;
    case 0x01: AR_W(ri, rd16(env, AR_R(13) + AR_R(rj)) & 0xffff); break;
    case 0x02: AR_W(ri, rd8(env, AR_R(13) + AR_R(rj)) & 0xff); break;
    case 0x03: AR_W(ri, rd32(env, AR_R(15) + xc * 4)); break;
    case 0x04: AR_W(ri, rd32(env, AR_R(rj))); break;
    case 0x05: AR_W(ri, rd16(env, AR_R(rj)) & 0xffff); break;
    case 0x06: AR_W(ri, rd8(env, AR_R(rj)) & 0xff); break;
    case 0x07:
        switch (rj) {
        case 0x0: env->regs[ri] = rd32(env, AR_R(15)); if (ri != 15) AR_W(15, AR_R(15) + 4); break; /* ld @r15+,ri */
        case 0x1: unpack_ps(env, AR_R(ri)); break;                                                   /* mov ri,ps */
        case 0x8: set_sr(env, ri, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + 4); break;               /* ld @r15+,Rs */
        case 0x9: if (ri == 0) { unpack_ps(env, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + 4); break; } /* ld @r15+,ps */
                  goto frn_unk;
        default: goto frn_unk;
        }
        break;

    /* ---- dmov load / enter ---- */
    case 0x08: AR_W(13, rd32(env, td * 4)); break;
    case 0x09: AR_W(13, rd16(env, td * 2)); break;
    case 0x0A: AR_W(13, rd8(env, td)); break;
    case 0x0B: AR_W(15, AR_R(15) - 4); wr32(env, AR_R(15), rd32(env, td * 4)); break;
    case 0x0C: wr32(env, AR_R(13), rd32(env, td * 4)); AR_W(13, AR_R(13) + 4); break;
    case 0x0D: wr16(env, AR_R(13), rd16(env, td * 2)); AR_W(13, AR_R(13) + 2); break;
    case 0x0E: wr8(env, AR_R(13), rd8(env, td)); AR_W(13, AR_R(13) + 1); break;
    case 0x0F: { uint32_t ea = AR_R(15) - 4; wr32(env, ea, AR_R(14)); AR_W(14, ea); AR_W(15, AR_R(15) - td * 4); break; }

    /* ---- stores ---- */
    case 0x10: wr32(env, AR_R(13) + AR_R(rj), AR_R(ri)); break;
    case 0x11: wr16(env, AR_R(13) + AR_R(rj), AR_R(ri)); break;
    case 0x12: wr8(env, AR_R(13) + AR_R(rj), AR_R(ri)); break;
    case 0x13: wr32(env, AR_R(15) + xc * 4, AR_R(ri)); break;
    case 0x14: wr32(env, AR_R(rj), AR_R(ri)); break;
    case 0x15: wr16(env, AR_R(rj), AR_R(ri)); break;
    case 0x16: wr8(env, AR_R(rj), AR_R(ri)); break;
    case 0x17:
        switch (rj) {
        case 0x0: push32(env, env->regs[ri]); break;         /* st ri,@-r15 */
        case 0x1: AR_W(ri, pack_ps(env)); break;             /* mov ps,ri */
        case 0x8: push32(env, get_sr(env, ri)); break;       /* st Rs,@-r15 */
        case 0x9: if (ri == 0) { push32(env, pack_ps(env)); break; } /* st ps,@-r15 */
                  goto frn_unk;
        default: goto frn_unk;
        }
        break;

    /* ---- dmov store / int #u8 ---- */
    case 0x18: wr32(env, td * 4, AR_R(13)); break;
    case 0x19: wr16(env, td * 2, AR_R(13)); break;
    case 0x1A: wr8(env, td, AR_R(13)); break;
    case 0x1B: wr32(env, td * 4, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + 4); break;
    case 0x1C: wr32(env, td * 4, rd32(env, AR_R(13))); AR_W(13, AR_R(13) + 4); break;
    case 0x1D: wr16(env, td * 2, rd16(env, AR_R(13))); AR_W(13, AR_R(13) + 2); break;
    case 0x1E: wr8(env, td, rd8(env, AR_R(13))); AR_W(13, AR_R(13) + 1); break;
    case 0x1F: {
        if (unlikely(etr_on > 0)) etr_ev6(env, 0x24, td, env->regs[12]);
#if !FRN_EXEC_JIT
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
            /* FRN_FIX_SETFLG=1: CAUSALITY TEST for the set_flg_obj pattern-drop bug. */
            if (td == 0x40 && env->regs[12] == 0x10010984u && env->regs[5] == 0) {
                static int fix = -1; if (fix < 0) fix = getenv("FRN_FIX_SETFLG") ? 1 : 0;
                if (fix) ar_wr(env, 5, 0xffffffffu);
            }
        }
        /* FRN_CPUCOM_ACK=<code hex>: EXPERIMENT. */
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
#endif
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

    /* ---- frame-relative loads/stores (hi4 2..7) ---- */
    case 0x20 ... 0x2F: AR_W(ri, rd32(env, AR_R(14) + sx8((w >> 4) & 0xff) * 4)); break;
    case 0x30 ... 0x3F: wr32(env, AR_R(14) + sx8((w >> 4) & 0xff) * 4, AR_R(ri)); break;
    case 0x40 ... 0x4F: AR_W(ri, rd16(env, AR_R(14) + sx8((w >> 4) & 0xff) * 2) & 0xffff); break;
    case 0x50 ... 0x5F: wr16(env, AR_R(14) + sx8((w >> 4) & 0xff) * 2, AR_R(ri)); break;
    case 0x60 ... 0x6F: AR_W(ri, rd8(env, AR_R(14) + sx8((w >> 4) & 0xff)) & 0xff); break;
    case 0x70 ... 0x7F: wr8(env, AR_R(14) + sx8((w >> 4) & 0xff), AR_R(ri)); break;

    /* ---- bit ops / logic / misc / ldm-stm (0x80..0x8F) ---- */
    case 0x80: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t & (xc + 0xf0)); break; }
    case 0x81: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t & ((xc << 4) + 0x0f)); break; }
    case 0x82: AR_W(ri, AR_R(ri) & AR_R(rj)); resflags(env, AR_R(ri), 32); break;
    case 0x83: unpack_ccr(env, pack_ccr(env) & td); break;
    case 0x84: { uint32_t v = rd32(env, AR_R(ri)) & AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
    case 0x85: { uint32_t v = (rd16(env, AR_R(ri)) & AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
    case 0x86: { uint32_t v = (rd8(env, AR_R(ri)) & AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }
    case 0x87: env->ilm = td & 0x1f; break;
    case 0x88: { uint32_t t = rd8(env, AR_R(ri)); resflags(env, (xc & t) & 0x0f, 8); break; }
    case 0x89: { uint32_t t = rd8(env, AR_R(ri)); resflags(env, ((xc << 4) & t) & 0xffff, 16); break; }
    case 0x8A: { uint32_t tmp = AR_R(ri) & 0xff; AR_W(ri, rd8(env, AR_R(rj)) & 0xff); wr8(env, AR_R(rj), tmp); break; }
    case 0x8B: AR_W(ri, AR_R(rj)); break;
    case 0x8C: for (int reg = 0; reg < 8; reg++) if (td & (1 << reg)) { env->regs[reg] = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + 4); } break;
    case 0x8D: for (int reg = 8; reg < 16; reg++) if (td & (1 << (reg - 8))) { AR_W(reg, rd32(env, AR_R(15))); AR_W(15, AR_R(15) + 4); } break;
    case 0x8E: for (int reg = 7; reg >= 0; reg--) if (td & (1 << (7 - reg))) { AR_W(15, AR_R(15) - 4); wr32(env, AR_R(15), env->regs[reg]); } break;
    case 0x8F: for (int reg = 15; reg > 7; reg--) if (td & (1 << (15 - reg))) { AR_W(15, AR_R(15) - 4); wr32(env, AR_R(15), AR_R(reg)); } break;

    /* ---- bit ops / logic / transfers / ldi:20 / ldi:32 (0x90..0x9F) ---- */
    case 0x90: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t | (xc & 0x0f)); break; }
    case 0x91: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), t | ((xc << 4) & 0xf0)); break; }
    case 0x92: AR_W(ri, AR_R(ri) | AR_R(rj)); resflags(env, AR_R(ri), 32); break;
    case 0x93: unpack_ccr(env, pack_ccr(env) | td); break;
    case 0x94: { uint32_t v = rd32(env, AR_R(ri)) | AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
    case 0x95: { uint32_t v = (rd16(env, AR_R(ri)) | AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
    case 0x96: { uint32_t v = (rd8(env, AR_R(ri)) | AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }
    case 0x97:
        switch (rj) {
        case 0x0: frn_badpc_check(env, AR_R(ri), "jmp"); frn_inplace_check(env, pc, AR_R(ri), "jmp"); env->pc = AR_R(ri); break;
        case 0x1:
#if !FRN_EXEC_JIT
            if (pc >= 0x10439674 && pc <= 0x104396d0) {
                static uint32_t _vs[16]; static int _vn;
                int f = 0; for (int k = 0; k < _vn; k++) if (_vs[k] == AR_R(ri)) f = 1;
                if (frn_tr_irq && !f && _vn < 16) { _vs[_vn++] = AR_R(ri);
                    fprintf(frn_tr_out ? frn_tr_out : stderr, "[task1-vtable] pc=%08x -> method=%08x (obj r4=%08x)\n", pc, AR_R(ri), AR_R(4)); }
            }
#endif
            frn_inplace_check(env, pc, AR_R(ri), "call");
            frn_cc_check(env, AR_R(ri), "call"); do_call(env, frn_steer_call(pc, AR_R(ri)), pc + 2, 0); break;
        case 0x2:
            if (ri != 0) goto frn_unk;
#if !FRN_EXEC_JIT
            frn_ui_init(); frn_ui_pop(env);
#endif
            frn_badpc_check(env, env->rp, "ret"); frn_cc_check(env, env->rp, "ret");
            etr_pend(2, env->rp, 0); env->pc = env->rp; break;
        case 0x3:
            if (ri != 0) goto frn_unk;
            {
                uint32_t ptr = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + 4);
                uint32_t ps = rd32(env, AR_R(15)); AR_W(15, AR_R(15) + 4);
                frn_badpc_check(env, ptr, "reti");
                if (unlikely(etr_on > 0)) { etr_ev5(env, 0x22, ptr); if (ar_on > 0) ar_pop(env, 1); }
#if !FRN_EXEC_JIT
                if (frn_ft_active && frn_ft_fp) fprintf(frn_ft_fp, "[FTRETI] ->0x%08x\n", ptr);
#endif
                unpack_ps(env, ps); env->pc = ptr; break;
            }
        case 0x4: env->d0 = s32(env->mdl) < 0; env->d1 = env->d0 ^ (s32(AR_R(ri)) < 0); env->mdh = env->d0 ? 0xffffffffu : 0; break;
        case 0x5: env->d0 = 0; env->d1 = 0; env->mdh = 0; break;
        case 0x6: div1_op(env, AR_R(ri)); break;
        case 0x7: div2_op(env, AR_R(ri)); break;
        case 0x8: AR_W(ri, sext(AR_R(ri), 8)); break;
        case 0x9: AR_W(ri, AR_R(ri) & 0xff); break;
        case 0xA: AR_W(ri, sext(AR_R(ri), 16)); break;
        case 0xB: AR_W(ri, AR_R(ri) & 0xffff); break;
        case 0xC: { int i; uint32_t v = AR_R(ri); AR_W(ri, 32); for (i = 0; i < 32; i++) if (!(v & (0x80000000u >> i))) { AR_W(ri, i); break; } break; }
        case 0xD: { int i; uint32_t v = AR_R(ri); AR_W(ri, 32); for (i = 0; i < 32; i++) if (v & (0x80000000u >> i)) { AR_W(ri, i); break; } break; }
        default: goto frn_unk;
        }
        break;
    case 0x98: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), (xc ^ t) & 0xff); break; }
    case 0x99: { uint32_t t = rd8(env, AR_R(ri)); wr8(env, AR_R(ri), ((xc << 4) ^ t) & 0xff); break; }
    case 0x9A: AR_W(ri, AR_R(ri) ^ AR_R(rj)); resflags(env, AR_R(ri), 32); break;
    case 0x9B: { uint32_t xl = frn_ifetch16(env, pc + 2); AR_W(ri, ((xc << 16) | xl) & 0xfffff); env->pc = pc + 4; break; }
    case 0x9C: { uint32_t v = rd32(env, AR_R(ri)) ^ AR_R(rj); wr32(env, AR_R(ri), v); resflags(env, v, 32); break; }
    case 0x9D: { uint32_t v = (rd16(env, AR_R(ri)) ^ AR_R(rj)) & 0xffff; wr16(env, AR_R(ri), v); resflags(env, v, 16); break; }
    case 0x9E: { uint32_t v = (rd8(env, AR_R(ri)) ^ AR_R(rj)) & 0xff; wr8(env, AR_R(ri), v); resflags(env, v, 8); break; }
    case 0x9F:
        switch (rj) {
        case 0x0: frn_badpc_check(env, AR_R(ri), "jmp:d"); frn_inplace_check(env, pc, AR_R(ri), "jmp:d"); go(env, AR_R(ri), 1); break;
        case 0x1: frn_inplace_check(env, pc, AR_R(ri), "call:d"); frn_cc_check(env, AR_R(ri), "call:d"); do_call(env, frn_steer_call(pc, AR_R(ri)), pc + 4, 1); break;
        case 0x2:
            if (ri != 0) goto frn_unk;
#if !FRN_EXEC_JIT
            frn_ui_init(); frn_ui_pop(env);
#endif
            frn_badpc_check(env, env->rp, "ret:d"); frn_cc_check(env, env->rp, "ret:d");
            etr_pend(2, env->rp, 0); go(env, env->rp, 1); break;
        case 0x3: if (ri == 0) break; goto frn_unk;                                         /* u_inte nop */
        case 0x6: if (ri == 0) { if (env->cc_z) env->mdl += 1; break; } goto frn_unk;       /* div3 */
        case 0x7: if (ri == 0) { if (env->d1) env->mdl = -env->mdl; break; } goto frn_unk;  /* div4s */
        case 0x8: AR_W(ri, frn_ifetch32(env, pc + 2)); env->pc = pc + 6; break;             /* ldi:32 */
        case 0x9: if (ri == 0) { AR_W(15, AR_R(14) + 4); AR_W(14, rd32(env, AR_R(15) - 4)); break; } goto frn_unk; /* leave */
        case 0xA: if (ri == 0) break; goto frn_unk;                                         /* nop */
        default: goto frn_unk;
        }
        break;

    /* ---- arithmetic / mul (0xA0..0xAF) ---- */
    case 0xA0: AR_W(ri, AR_R(ri) + xc); break;
    case 0xA1: AR_W(ri, AR_R(ri) + (uint32_t)(-16 + (int)xc)); break;
    case 0xA2: AR_W(ri, AR_R(ri) + AR_R(rj)); break;
    case 0xA3: AR_W(15, AR_R(15) + sx8(td) * 4); break;
    case 0xA4: { uint32_t a = AR_R(ri); env->cc_c = carry32(a, xc); env->cc_v = scarry32(a, xc); AR_W(ri, a + xc); resflags(env, AR_R(ri), 32); break; }
    case 0xA5: { uint32_t nx = (uint32_t)(-16 + (int)xc); uint32_t a = AR_R(ri); env->cc_c = carry32(a, nx); env->cc_v = scarry32(a, nx); AR_W(ri, a + nx); resflags(env, AR_R(ri), 32); break; }
    case 0xA6: { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = carry32(a, b); env->cc_v = scarry32(a, b); AR_W(ri, a + b); resflags(env, AR_R(ri), 32); break; }
    case 0xA7: AR_W(ri, addc_op(env, AR_R(ri), AR_R(rj))); resflags(env, AR_R(ri), 32); break;
    case 0xA8: { uint32_t a = AR_R(ri); env->cc_c = (a < xc); env->cc_v = sborrow32(a, xc); resflags(env, a - xc, 32); break; }
    case 0xA9: { uint32_t nx = (uint32_t)(-16 + (int)xc), a = AR_R(ri); env->cc_c = (a < nx); env->cc_v = sborrow32(a, nx); resflags(env, a - nx, 32); break; }
    case 0xAA: { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = (a < b); env->cc_v = sborrow32(a, b); resflags(env, a - b, 32); break; }
    case 0xAB: { uint64_t res = (uint64_t)AR_R(ri) * (uint64_t)AR_R(rj); resflags(env, res, 64); env->mdl = res & M32; env->mdh = (res >> 32) & M32; env->cc_v = (env->mdh != 0); break; }
    case 0xAC: { uint32_t a = AR_R(ri), b = AR_R(rj); env->cc_c = (a < b); env->cc_v = sborrow32(a, b); AR_W(ri, a - b); resflags(env, AR_R(ri), 32); break; }
    case 0xAD: AR_W(ri, subc_op(env, AR_R(ri), AR_R(rj))); resflags(env, AR_R(ri), 32); break;
    case 0xAE: AR_W(ri, AR_R(ri) - AR_R(rj)); break;
    case 0xAF: { int64_t res = (int64_t)s32(AR_R(ri)) * (int64_t)s32(AR_R(rj)); uint64_t u = (uint64_t)res; resflags(env, u, 64); env->mdl = u & M32; env->mdh = (u >> 32) & M32; env->cc_v = (env->mdh != 0 && env->mdh != M32); break; }

    /* ---- shifts / sr moves / mulh (0xB0..0xBF) ---- */
    case 0xB0: AR_W(ri, lsr_op(env, AR_R(ri), xc & 0x1f)); break;
    case 0xB1: AR_W(ri, lsr_op(env, AR_R(ri), (xc + 16) & 0x1f)); break;
    case 0xB2: AR_W(ri, lsr_op(env, AR_R(ri), AR_R(rj) & 0x1f)); break;
    case 0xB3: set_sr(env, rj, AR_R(ri)); break;
    case 0xB4: { int sh = xc; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
    case 0xB5: { int sh = xc + 16; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
    case 0xB6: { int sh = AR_R(rj) & 0x1f; env->cc_c = (((uint64_t)0x100000000ULL >> sh) & AR_R(ri)) != 0; AR_W(ri, (sh >= 32) ? 0 : (AR_R(ri) << sh)); resflags(env, AR_R(ri), 32); break; }
    case 0xB7: AR_W(ri, get_sr(env, rj)); break;
    case 0xB8: AR_W(ri, asr_op(env, AR_R(ri), xc & 0x1f)); break;
    case 0xB9: AR_W(ri, asr_op(env, AR_R(ri), (xc + 16) & 0x1f)); break;
    case 0xBA: AR_W(ri, asr_op(env, AR_R(ri), AR_R(rj) & 0x1f)); break;
    case 0xBB: { uint32_t res = (AR_R(ri) & 0xffff) * (AR_R(rj) & 0xffff); resflags(env, res, 32); env->mdl = res; break; }
    case 0xBF: { uint32_t res = (uint32_t)(sext(AR_R(ri), 16) * sext(AR_R(rj), 16)); resflags(env, res, 32); env->mdl = res; break; }

    /* ---- ldi:8 (hi4 == 0xC) ---- */
    case 0xC0 ... 0xCF: AR_W(ri, (w >> 4) & 0xff); break;

    /* ---- call direct (hi5 == 0x1A / 0x1B) ---- */
    case 0xD0 ... 0xD7: { int32_t d = w & 0x7ff; if (d & 0x400) d -= 0x800; do_call(env, pc + 2 + d * 2, pc + 2, 0); break; }
    case 0xD8 ... 0xDF: { int32_t d = w & 0x7ff; if (d & 0x400) d -= 0x800; do_call(env, pc + 2 + d * 2, pc + 4, 1); break; }

    /* ---- branch family (hi4 E/F) ---- */
    case 0xE0 ... 0xFF: {
        int op_b = op & 0xf;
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

    /* ---- unknown: leave pc advanced by 2 (skeleton tolerance) ---- */
    default:
    frn_unk:
#if !FRN_EXEC_JIT
        { static int lu=-1; static long ucnt=0;
          if(lu<0) lu=getenv("FRN_LOG_UNK")?1:0;
          if(lu){
            /* only log in the kernel/scheduler/activation range to cut noise; set FRN_LOG_UNK=all for everything */
            static int all=-1; if(all<0) all=getenv("FRN_LOG_UNK_ALL")?1:0;
            if(all || (pc>=0x1000c000u && pc<=0x10012000u))
              if(ucnt++ < 2000)
                fprintf(frn_tr_out?frn_tr_out:stderr,"[unk] pc=%08x w=%04x\n", pc, w); } }
#endif
        break;
    }

    if (had_pending) {
        env->pc = pending;
    }
