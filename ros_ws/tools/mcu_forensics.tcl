# 下位机卡死取证：halt 后读故障寄存器、当前寄存器与异常栈帧候选。
# 用法：openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -f mcu_forensics.tcl
proc fp {} {
  set msp [lindex [reg msp] end]
  set psp [lindex [reg psp] end]
  echo "FORENSIC_BEGIN"
  echo "PC=[reg pc]"
  echo "SP=[reg sp]"
  echo "LR=[reg lr]"
  echo "MSP=$msp"
  echo "PSP=$psp"
  echo "XPSR=[reg xpsr]"
  echo "CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR=[mdw 0xE000ED28 6]"
  echo "ICSR=[mdw 0xE000ED04 1]"
  echo "SHCSR=[mdw 0xE000ED24 1]"
  echo "MSP_FRAME($msp)=[mdw $msp 8]"
  echo "PSP_FRAME($psp)=[mdw $psp 8]"
  echo "FORENSIC_END"
}
init
# 允许在 WFI/STOP 下挂停（H7 低功耗调试 errata 的绕过）；复位后需重新设置。
mww 0x5C001004 0x3
sleep 5
halt
fp
resume
shutdown
