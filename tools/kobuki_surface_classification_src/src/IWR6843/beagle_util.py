import os


LEDOFF="1"
LEDON="0"

def ledSetup():
    # setup LED4 for indicator 
    LEDPATHTRIG='/sys/class/leds/beaglebone:green:usr4/trigger'

    f=open(LEDPATHTRIG, "w")
    f.write("none")
    f.close


def ledOff():
    osString = "echo '0' > /sys/class/leds/beaglebone:green:usr4/brightness"
    os.system(osString)


def ledOn():
    osString = "echo '1' > /sys/class/leds/beaglebone:green:usr4/brightness"
    os.system(osString)


def ledTogg(f):
    f.seek(0)
    stat = f.read()
    if stat == LEDOFF:
        f.write(LEDON)
    else:
        f.write(LEDOFF)




