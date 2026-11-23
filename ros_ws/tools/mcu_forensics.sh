#!/bin/bash
# 下位机卡死后取证（不烧录、不复位）：挂停读故障寄存器/PC/异常栈帧，并映射到函数。
# 用法：bash mcu_forensics.sh
# 注意：halt 会让固件暂停约 1 s（电机保持最后指令），车必须处于静止状态。
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ELF=/home/gzu-prink/2026_new_sentry/stm32_ws/sentinel/gcc/build/sentinel_fw.elf
OUT=$(timeout 25 openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
      -f "$HERE/mcu_forensics.tcl" 2>&1)
echo "$OUT" | sed -n '/FORENSIC_BEGIN/,/FORENSIC_END/p'

pc=$(echo "$OUT" | sed -n 's/^PC=.*: \(0x[0-9a-fA-F]*\).*/\1/p' | head -1)
echo "---- 当前 PC $pc ----"
[ -n "$pc" ] && arm-none-eabi-addr2line -f -e "$ELF" "$pc" 2>/dev/null

# 异常栈帧：R0,R1,R2,R3,R12,LR,PC,xPSR —— 取第 7 个 word 作为 faulting PC
for tag in MSP PSP; do
  line=$(echo "$OUT" | grep "^${tag}_FRAME" | head -1)
  [ -z "$line" ] && continue
  words=$(echo "$line" | sed 's/^.*: //')
  fault_pc=$(echo "$words" | awk '{print $7}')
  xpsr=$(echo "$words" | awk '{print $8}')
  [ -z "$fault_pc" ] && continue
  # 只解码像代码地址的帧（0x08xxxxxx），避免把栈上的数据当 PC
  case "$fault_pc" in 08*) ;; *) continue ;; esac
  echo "---- ${tag} 栈帧 PC=$fault_pc xPSR=$xpsr ----"
  arm-none-eabi-addr2line -f -e "$ELF" "0x$fault_pc" 2>/dev/null || true
done
