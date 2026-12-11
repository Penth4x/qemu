# qemu-frn: debugging the K10D firmware (FR CPU, `-machine k10d`)

How this emulator is used to make the recompiled K10D firmware behave like the original. The
methodology itself (the divergence loop, bug classes, fixer tools) lives in the firmware repo:
`k10d-firmware-c/DEBUGGING_METHODOLOGY.md` and `BESTIARY.md`.

```bash
build/qemu-system-frn -machine k10d -bios FWDC162B.BIN -display none -serial null -monitor none
build/qemu-system-frn -machine k10d -bios FWDC162B.BIN -display sdl        # interactive, rear LCD + buttons
```

Everything below is controlled by environment variables read in `target/frn/op_helper.c` (CPU-side)
and `hw/frn/` (machine, display, companion CPU). All run deterministically: the same image and the
same settings give the same instruction-for-instruction run.

## Effect trace — `FRN_ETRACE`

A compact binary record of what the code does, comparable across two different compilers (the
original Pentax build and a recompile): loads, stores, calls, returns, interrupts and the RTOS
current task. Instruction-level traces are not comparable across compilers; effects are.

| Variable | Meaning |
|---|---|
| `FRN_ETRACE=file` | write the trace (header `ETR1`) |
| `FRN_ETRACE_MAXINSN=n` | flush and exit after n instructions |
| `FRN_ETRACE_TASKVAR=addr[:bytes]` | the RTOS current-task variable (default `0x6a003758:2`) |

Records (little-endian, byte-packed, first byte = type):

| Type | Record | Size |
|---|---|---|
| 0x01/02/04 | LOAD width 1/2/4: u32 addr, u32 value | 9 |
| 0x11/12/14 | STORE width 1/2/4: u32 addr, u32 value | 9 |
| 0x20 | CALL: u32 target, u32 return address, r4 r5 r6 r7 — registers as seen on ARRIVAL, so `call:d` delay-slot arguments are included | 25 |
| 0x21 | RET: u32 to, r4 on arrival (includes `ret:d` delay-slot results) | 9 |
| 0x22 | RETI: u32 to | 5 |
| 0x23 | IRQ: u8 vector, u32 handler | 6 |
| 0x24 | INT: u8 number, u32 r12 | 6 |
| 0x30 | SPPG: stack page (informational only) | 5 |
| 0x31 | ICNT: u64 instruction count, every 2^16 instructions | 9 |
| 0x32 | TASK: u16 current-task id, when the task variable changes | 3 |

Instruction-stream immediates are not loads. The decoder / differ is `k10d-firmware-c/scripts/etr.py`
(`diff`, `fdiff`, `calls`, `tail`, `dump`). Traced speed is ~5M instructions/s; stock boot goes idle at
~107M instructions.

## State-triggered input — `FRN_INPUT`

Rear-button input fired by **firmware state**, never by wall clock or a fixed instruction count (a
recompiled image executes more instructions than stock to reach the same point).

```
FRN_INPUT='<trigger>:<action>;<trigger>:<action>;...'      steps run in order
  trigger  idle=N          the RTOS current-task variable unchanged for N instructions (settled)
           pc=0xADDR[*K]   execution reaches ADDR for the K-th time (a function entry: the K-th call)
           insns=N         N instructions after the previous step (hold times)
           ...~N           deadline: not reached within N instructions -> "[input] FAIL step ..." and exit 3
  action   key=NAME        press + release (qcode: up down left right ret m s a e g w c d z u r x i v f delete)
           down=NAME / up=NAME   hold / release
           pause           stop the VM (QMP STOP): screendump, then `cont`
           exit            flush the effect trace and exit 0
           mark            log only
           gpio107=HEX     set the 0x50000107 input level (as FRN_GPIO107); the firmware samples it
                           when the next button record arrives, so follow it with a key press
```

| Variable | Meaning |
|---|---|
| `FRN_INPUT_TIMEOUT=n` | default per-step deadline (1e9 instructions) |
| `FRN_INPUT_TASKVAR=addr` | the variable `idle=` watches (default 0x6a003758, halfword) |
| `FRN_GPIO107=hex` | initial 0x50000107 input level (default 0x80; bit 0x20 = video-out cable detect, active low) |
| `FRN_KEY_GAP=M` | minimum spacing of button records, in millions of instructions (default 6); shorter holds are stretched |

Every step logs `[input] step <i> <trigger>:<action> ic=<n>` on stderr. The wrapper
`k10d-firmware-c/scripts/input_run.py` resolves `fn=NAME` triggers per image, answers each `pause` with
a screenshot, and reports `RESULT: PASS/FAIL`. The older `FRN_KEYS` (status messages at fixed
instruction counts) and `FRN_KEYPULSE` remain for compatibility; do not use them for comparisons.

## Wild jumps — `[BADPC]`

On by default (`FRN_BADPC_OFF=1` disables, `FRN_BADPC_NOHALT=1` continues). A call, jump or return to
an address below the firmware base 0x10000000 (a null or wild function pointer) prints

```
[BADPC] *** call -> 0x00000000 ... ***
        FROM pc=...  rp=...  sp=...
        r4=... r5=... r6=... r7=... r8=...
```

and the emulator exits with status 0 — treat an unexpected exit 0 as a crash, not a pass. `sp` in
0x87xx is the interrupt stack.

## Other instruments (narrower questions)

| Variable | Use |
|---|---|
| `FRN_ARITY=file` | observed argument arity per executed function (with `FRN_ETRACE`) |
| `FRN_FT`, `FRN_FT_FROM/TO/WIN`, `FRN_FT_FULLREGS` | function-entry PC stream, optionally with registers |
| `FRN_UNINIT=1` | report reads of SDRAM never written since power-on (at the read) |
| `FRN_CODECHECK=file` | indirect call/jump/return to a non-entry, non-return-site address |
| `FRN_GUARD_LO/HI` | trap execution entering a given code range (e.g. stock code from a recompile) |
| `FRN_DISAS_LO/HI`, `FRN_PCLOG*`, `FRN_WRWATCH*`, `FRN_RDWATCH*`, `FRN_WRAT_PC`, `FRN_RDAT_PC` | windowed disassembly, PC logs, memory watchpoints |
| `FRN_TRACE_CALLS`, `FRN_TRACE_IRQ`, `FRN_CALL*` | text call / IRQ logs |
| `FRN_SNAP*`, `FRN_TCB_DUMP*`, `FRN_DUMP_*`, `FRN_FB_DUMP` | state dumps (memory ranges, RTOS TCBs, companion registry, framebuffer) |
| `FRN_SPI_*`, `FRN_CPUCOM_*`, `FRN_DSP_*`, `FRN_IMG_*`, `FRN_SD*`, `FRN_P67*` | device-model logging and overrides (companion CPU, DSP, image processor, SD card, body controller) |
| `FRN_POKE*`, `FRN_WAKE*`, `FRN_SETFLG`, `FRN_FORCE`, `FRN_STEER*` | experimental state injection — not for comparisons with stock |

The effect trace plus state-triggered input supersede these for finding where a recompile diverges.
