# Kernel messages go to dmesg only, not to the serial console (115200 baud). Printing one line
# there blocks interrupts for ~7.5 ms and makes the navboard UART overrun (3-4 samples lost).
# Parrot's own firmware boots with loglevel=4 for the same reason.
echo "1 4 1 7" > /proc/sys/kernel/printk
# Keep the UARTs awake, as Parrot's boot script does ("disable PM on all UARTs"): with the
# default sleep_timeout of 5 s the navboard UART loses bytes (framing errors, lost samples).
# The program also does it (flair-hds 1a4bc9a); this line covers older builds.
for n in 0 1 2 3; do echo 0 > /sys/devices/platform/omap-hsuart.$n/sleep_timeout; done
./ctrl1_RL_nrt -a autodetect -p 9000 -l /tmp -x ctrl1_RL_ardrone2.xml -n Drone_0 -t ardrone2
