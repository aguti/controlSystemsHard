# Barrido de pines Arduino: todos a 1, luego cada uno a 0 durante 150 ms; mira TIM2->CNT
proc rd {a} { return [lindex [read_memory $a 32 1] 0] }
proc wr {a v} { write_memory $a 32 [list $v] }
set GPIO(A) 0x40020000; set GPIO(B) 0x40020400; set GPIO(C) 0x40020800
# nombre puerto pin
set pins {
 D2 A 10  D3 B 3  D4 B 5  D5 B 4  D6 B 10  D7 A 8  D8 A 9  D9 C 7  D10 B 6
 D11 A 7  D12 A 6  D13 A 5  D14 B 9  D15 B 8  A2 A 4  A3 B 0  A4 C 1  A5 C 0
}
halt
# configura como salidas push-pull a 1
foreach {n p b} $pins {
  set base $GPIO($p)
  wr [expr {$base + 0x18}] [expr {1 << $b}]
  set m [rd $base]
  set m [expr {($m & ~(3 << (2*$b))) | (1 << (2*$b))}]
  wr $base $m
}
sleep 300
foreach {n p b} $pins {
  set base $GPIO($p)
  set c0 [rd 0x40000024]
  wr [expr {$base + 0x18}] [expr {1 << ($b + 16)}]
  sleep 150
  wr [expr {$base + 0x18}] [expr {1 << $b}]
  sleep 400
  set c1 [rd 0x40000024]
  set d [expr {(($c1 - $c0) + 0x80000000) % 0x100000000 - 0x80000000}]
  echo [format "%-4s P%s%-2d  delta_encoder = %d" $n $p $b $d]
}
# todo a 0 y reset
foreach {n p b} $pins { wr [expr {$GPIO($p) + 0x18}] [expr {1 << ($b + 16)}] }
reset run
