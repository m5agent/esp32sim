# Legacy Xesppie compare and NOT, assembled by riscv32-esp-elf-as
# -march=rv32imafc_zicsr_zifencei_xesppie (esp-14.2.0_20260121).
.text
.option norvc

# esp.vcmp.eq.s16 operand fields and fixed-bit boundaries
esp.vcmp.eq.s16 q2,q0,q1
esp.vcmp.eq.s16 q0,q0,q1
esp.vcmp.eq.s16 q1,q0,q1
esp.vcmp.eq.s16 q3,q0,q1
esp.vcmp.eq.s16 q4,q0,q1
esp.vcmp.eq.s16 q5,q0,q1
esp.vcmp.eq.s16 q6,q0,q1
esp.vcmp.eq.s16 q7,q0,q1
esp.vcmp.eq.s16 q2,q1,q1
esp.vcmp.eq.s16 q2,q2,q1
esp.vcmp.eq.s16 q2,q3,q1
esp.vcmp.eq.s16 q2,q4,q1
esp.vcmp.eq.s16 q2,q5,q1
esp.vcmp.eq.s16 q2,q6,q1
esp.vcmp.eq.s16 q2,q7,q1
esp.vcmp.eq.s16 q2,q0,q0
esp.vcmp.eq.s16 q2,q0,q2
esp.vcmp.eq.s16 q2,q0,q3
esp.vcmp.eq.s16 q2,q0,q4
esp.vcmp.eq.s16 q2,q0,q5
esp.vcmp.eq.s16 q2,q0,q6
esp.vcmp.eq.s16 q2,q0,q7
.insn 4, 0x0401b15f
.insn 4, 0x0401bd5f
.insn 4, 0x0401a55f
.insn 4, 0x0401955f
.insn 4, 0x0401f55f
.insn 4, 0x0401355f
.insn 4, 0x0400b55f
.insn 4, 0x0403b55f
.insn 4, 0x0405b55f
.insn 4, 0x0409b55f
.insn 4, 0x0411b55f
.insn 4, 0x0421b55f
.insn 4, 0x0441b55f
.insn 4, 0x0481b55f
.insn 4, 0x0501b55f
.insn 4, 0x0601b55f
# esp.notq operand fields and fixed-bit boundaries
esp.notq q5,q2
esp.notq q0,q2
esp.notq q1,q2
esp.notq q2,q2
esp.notq q3,q2
esp.notq q4,q2
esp.notq q6,q2
esp.notq q7,q2
esp.notq q5,q0
esp.notq q5,q1
esp.notq q5,q3
esp.notq q5,q4
esp.notq q5,q5
esp.notq q5,q6
esp.notq q5,q7
.insn 4, 0x400626df
.insn 4, 0x40062adf
.insn 4, 0x400632df
.insn 4, 0x400602df
.insn 4, 0x400662df
.insn 4, 0x4006a2df
.insn 4, 0x400722df
.insn 4, 0x400422df
.insn 4, 0x400222df
.insn 4, 0x400e22df
.insn 4, 0x401622df
.insn 4, 0x402622df
.insn 4, 0x404622df
.insn 4, 0x408622df
.insn 4, 0x410622df
.insn 4, 0x420622df
.insn 4, 0x440622df
.insn 4, 0x480622df
.insn 4, 0x500622df
