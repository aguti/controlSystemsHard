init
set state [read_memory 0x20000000 32 10]
if {[lindex $state 0] != 0x50494431 || [lindex $state 2] == 3} {
    error "Expected idle PID firmware"
}
mww 0x20000024 1
mww 0x20000004 3
set log [open "respuesta.csv" w]
puts $log "ms,position,reference,drive,status,encoder_offset"
set elapsed 0
set start [lindex $state 3]
set offsets {{14500 16} {15200 -16}}
set fault 0
while {$elapsed < 15900} {
    set state [read_memory 0x20000000 32 10]
    set elapsed [expr {[lindex $state 3] - $start}]
    set position [lindex $state 4]
    set drive [lindex $state 6]
    if {$position > 0x7fffffff} { set position [expr {$position - 0x100000000}] }
    if {$drive > 0x7fffffff} { set drive [expr {$drive - 0x100000000}] }
    set status [lindex $state 2]
    set offset 0
    if {[llength $offsets] && $elapsed >= [lindex $offsets 0 0]} {
        set offset [lindex $offsets 0 1]
        set count [lindex [read_memory 0x40000024 32 1] 0]
        mww 0x40000024 [expr {($count + $offset) & 0xffffffff}]
        set offsets [lrange $offsets 1 end]
    }
    puts $log [format "%d,%d,%d,%d,%d,%d" $elapsed $position [lindex $state 5] $drive $status $offset]
    if {$status >= 5} { set fault $status; break }
    sleep 10
}
mww 0x20000004 255
sleep 20
close $log
set status [lindex [read_memory 0x20000000 32 10] 2]
echo "Final status $status"
if {$status != 0} { error "Motor did not stop" }
if {$fault != 0} { error "Motor fault during bench test: $fault" }
shutdown
