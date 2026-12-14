from vex import *
import math
front = 0
right = 1
skills = 2
yoink = 3

AUTON_SIDE = skills
SAFE = False

brain = Brain()
TL = Motor(Ports.PORT13, GearSetting.RATIO_18_1, True)
L = Motor(Ports.PORT12, GearSetting.RATIO_18_1, False)
BL = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)
TR = Motor(Ports.PORT16, GearSetting.RATIO_18_1, False)
R = Motor(Ports.PORT15, GearSetting.RATIO_18_1, True)
BR = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)

A = Motor(Ports.PORT2, GearSetting.RATIO_36_1, True)
B = Motor(Ports.PORT3, GearSetting.RATIO_36_1, False)
CB = Motor(Ports.PORT5, GearSetting.RATIO_36_1, True)

C = DigitalOut(brain.three_wire_port.b)

X = Rotation(Ports.PORT18, True)
Z = Rotation(Ports.PORT18, True)
I = Inertial(Ports.PORT10)

CTRL = Controller(PRIMARY)

x = 0
y = 0
previous_angle = 0
flipped = False
num = 0

data = []
t_data = []
getdata = True

def sign(x):
    if abs(x) == x:
        return 1
    else:
        return -1

def justl(st: str, x: int):
    return st + ((x - len(st)) * " ")

def screen_status(*txt, row=1):
    CTRL.screen.clear_row(row)
    CTRL.screen.set_cursor(row, 1)

    for t in txt:
        CTRL.screen.print(t, precision=0)
        CTRL.screen.print(" ")
        if t == "\n":
            CTRL.screen.new_line()

#----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

class PID:
    def __init__(self, accel: float, inertia: float, drag: float, predictive_momentum: float = 0, max_integral: float = 50):
        self.kp = accel
        self.ki = inertia
        self.kd = drag
        self.max_integral = max_integral
        self.predictive_momentum = predictive_momentum
        self.previous_error = 0
        self.integral = 0
        self.timer = 0
    
    def calculate(self, error, dt=0.01):
        self.timer += dt
        d_err = (error - self.previous_error) / dt

        pred_error = error + (d_err * self.predictive_momentum)

        p_term = self.kp * pred_error
        self.integral += error * dt
        self.integral = max(-self.max_integral, min(self.max_integral, self.integral))
        i_term = self.ki * self.integral
        d_term = self.kd * d_err
        if abs(self.previous_error - error) <= 0.02 and self.timer >= 1.25:
            return "end"
        self.previous_error = error
        return (p_term + i_term + d_term)

    def reset(self):
        self.previous_error = 0
        self.integral = 0
        self.timer = 0

XDriver = PID(1.33, 0, 0.045)
ZDriver = PID(1.33, 0, 0.045)
Rotater = PID(0.53, 0, 0.045)
Lifter = PID(0.1, 0, 0.01)
Aligner = PID(2, 0, 0, 0.3)

def multifunction(motion: list[float] = [0.0, 0.0], motion_cap: float = 10,
                  rotate: float = 0, rotate_cap: float = 10, swing_strength = 0,
                  lift: float = 0, lift_cap: float = 10,
                  timeout: int = 10000, pause: int = 150):
    ZDriver.reset()
    XDriver.reset()
    Lifter.reset()
    Rotater.reset()

    start_time = brain.timer.time(MSEC)
    start_z, start_x = X.position(), Z.position()
    start_rotation, start_height = I.rotation(), L.position()

    zdriving = True
    xdriving = True
    lifting = True
    rotating = True

    if lift > 0:
        lift_cap *= 2.4

    z = motion[0]
    if len(motion) > 1:
        x = motion[1]

    while brain.timer.time(MSEC) - start_time < timeout:

        z_voltage, x_voltage, r_voltage, l_voltage = 0, 0, 0, 0

        if zdriving:
            z_error = z - ((Z.position() - start_z) * math.pi / 180)
            z_output = ZDriver.calculate(z_error)

            if -0.3 < z_error and z_error < 0.3:
                zdriving = False

            if z_output == "end":
                zdriving = False
                z_output = 0

            z_voltage = max(-motion_cap, min(motion_cap, z_output))
            print("Z", str(round(z_error)), "->", str(round(z_voltage, 2)))
        
        if xdriving:
            x_error = x - ((X.position() - start_x) * math.pi / 180)
            x_output = XDriver.calculate(x_error)

            if -0.3 < x_error and x_error < 0.3:
                xdriving = False

            if x_output == "end":
                xdriving = False
                x_output = 0

            x_voltage = max(-motion_cap, min(motion_cap, x_output))
            print("X", str(round(x_error)), "->", str(round(x_voltage, 2)))


        if rotating:
            r_error = rotate + start_rotation - I.rotation()
            r_output = Rotater.calculate(r_error)

            if -2.2 < r_error and r_error < 2.2:
                rotating = False

            if r_output == "end" and -4.4 < r_error < 4.4:
                break
            elif r_output == "end":
                r_output = 0

            r_voltage = max(-rotate_cap, min(rotate_cap, r_output))
            print("R", str(round(r_error)), "->", str(round(r_voltage, 2)))

        if lifting: 
            l_error = lift + start_height - L.position()
            l_output = Lifter.calculate(l_error)

            if -35 < l_error and l_error < 35:
                lifting = False

            if l_output == "end":
                lifting = False
                l_output = 0

            l_voltage = max(-lift_cap, min(lift_cap, l_output))
            print("L", str(round(l_error)), "->", str(round(l_voltage, 2)))

        L.spin(FORWARD, z_voltage + (r_voltage * (1 - (swing_strength / 2))), VOLT)
        R.spin(FORWARD, z_voltage - (r_voltage * (1 - (swing_strength / 2))), VOLT)

        TL.spin(FORWARD, z_voltage + x_voltage + r_voltage, VOLT)
        BL.spin(FORWARD, z_voltage - x_voltage + r_voltage, VOLT)

        TR.spin(FORWARD, z_voltage - x_voltage - (r_voltage * (1 - swing_strength)), VOLT)
        BR.spin(FORWARD, z_voltage + x_voltage - (r_voltage * (1 - swing_strength)), VOLT)

        for M in [A, B]:
            M.spin(FORWARD, l_voltage, VOLT)
        
        wait(10, MSEC)


        for motor in [TL, L, BL, TR, R, BR]:
            motor.stop()
        for M in [A, B]:
            M.stop(HOLD)

        if not (zdriving or xdriving or rotating or lifting):
            break

    wait(pause, MSEC)
    print("Final Z Error:", z_error)
    print("Final X Error:", x_error)
    print("Final Rotation Error:", r_error)
    print("Final Lift Error:", l_error)

def f(drive: list = [[0, 0], 0], rotate: list = [0, 0], lift: list = [0, 0], pause: int = 150, timeout: int = 10000):

    if len(drive) < 2:
        drive.append(10)
    if len(rotate) < 2:
        rotate.append(10)
    if len(lift) < 2:
        lift.append(10)
    multifunction(drive[0], drive[1], rotate[0], rotate[1], lift[0], lift[1], timeout, pause)

#----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

def claw(pause=0):
    C.set(not C.value())
    wait(pause)

def z_fix(x):
    if x > 0:
        return (x ** 1.5) / 10
    else:
        return ((-x) ** 1.5) / -10

def x_fix(x):
    if x > 30:
        return ((x - 30) ** 2) / 49
    elif x < -30:
        return ((x + 30) ** 2) / -49
    else:
        return 0

def chainbar(flip_mode=0):
    global flipped

    dir = FORWARD
    if (flipped and flip_mode == 0) or flip_mode == -1:
        dir = REVERSE

    A.spin(dir, 10, PERCENT)
    B.spin(dir, 10, PERCENT)
    
    CB.spin(dir, 100, RPM)
    while CTRL.buttonR1.pressing():
        pass
    CB.stop()
    A.stop()
    B.stop()
    flipped = not flipped

#----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

def givemedata():
    global getdata

    print(end="[")

    getdata = False
    rawdata = brain.sdcard.loadfile("data.txt")
    data = rawdata.decode("utf-8")
    datalist = data.split("\n")
    for txt in datalist:
        print(end=txt + ", ")
        sleep(0.1, MSEC)


#----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

def autonomous():
    brain.screen.clear_screen()
    if AUTON_SIDE == 0:
        """f(drive=[[15], 7], lift=[400])
        f(rotate=[90, 8])
        f(drive=[[999], 4], lift=[300], pause=0)
        f(drive=[[-1.4], 6], lift=[-350])
        claw(250) #Pre-load placed
        f(drive=[[-4], 4])
        f(drive=[[[0, -24], 8], 0])
        f(drive=[[4], 4])"""

        f(drive=[[]], rotate=[90, 10])

"""
if AUTON_SIDE == 0:
    multifunction(lift=200, pause=200)
    multifunction(lift=-200, pause=300)
    multifunction(motion=[15], motion_cap=7, lift=400)
    multifunction(rotate=90, rotate_cap=8)
    multifunction(motion=[999], motion_cap=4, lift=300, pause=0)
    multifunction(motion=[-1.4], motion_cap=6, lift=-350)
    claw(250) # Pin 1 Placed
    multifunction(motion=[-16], motion_cap=7)
    multifunction(rotate=-45)
    multifunction(motion=[26.3], motion_cap=5, lift=-800, pause=0)
    claw(150) # Pin 2 Grabbed
    multifunction(lift=200)
    multifunction(motion=[6.7], motion_cap=5, lift=650)
    multifunction(rotate=135, rotate_cap=4, pause=0)
    multifunction(motion=[13.5], motion_cap=6, lift=450, pause=0)
    multifunction(lift=-900, pause=0)
    claw(250) # Pin 2 Placed
    multifunction(motion=[-15.5], motion_cap=8, lift=-500)
    multifunction(rotate=-45, rotate_cap=6)
    multifunction(motion=[26.5], motion_cap=6, pause=0)
    claw(150) # Pin 3 Grabbed
    multifunction(motion=[7], motion_cap=6, lift=1300)
    multifunction(rotate=135, rotate_cap=8)
    #multifunction(motion=[999], motion_cap=4, lift=650, pause=0)
    #multifunction(motion=[-1], motion_cap=6, lift=-100)

elif AUTON_SIDE == 1:
    multifunction(lift=200, pause=200)
    multifunction(lift=-200, pause=300)
    multifunction(motion=[15], motion_cap=7, lift=400)
    multifunction(rotate=-90, rotate_cap=8)
    multifunction(motion=[999], motion_cap=4, lift=300, pause=0) 
    multifunction(motion=[-1.4], motion_cap=6, lift=-350)
    claw(250) # Pin 1 Placed
    multifunction(motion=[-16], motion_cap=7)
    multifunction(rotate=45)
    multifunction(motion=[26.3], motion_cap=5, lift=-800, pause=0)
    claw(150) # Pin 2 Grabbed
    multifunction(lift=200)
    multifunction(motion=[6.7], motion_cap=5, lift=650)
    multifunction(rotate=-135, rotate_cap=4, pause=0)
    multifunction(motion=[13.5], motion_cap=6, lift=450, pause=0)
    multifunction(lift=-900, pause=0)
    claw(250) # Pin 2 Placed
    multifunction(motion=[-15.5], motion_cap=8, lift=-500)
    multifunction(rotate=45, rotate_cap=6)
    multifunction(motion=[26.5], motion_cap=6, pause=0)
    claw(150) # Pin 3 Grabbed
    multifunction(motion=[7], motion_cap=6, lift=1300)
    multifunction(rotate=-135, rotate_cap=8)
    #multifunction(motion=[999], motion_cap=4, lift=650, pause=0)
    #multifunction(motion=[-1], motion_cap=6, lift=-100)

elif AUTON_SIDE == 2:
    multifunction(lift=200, pause=200)
    multifunction(lift=-200, pause=300)
    multifunction(motion=[15], motion_cap=7, lift=400)
    multifunction(rotate=90, rotate_cap=8)
    multifunction(motion=[999], motion_cap=4, lift=300, pause=0)
    multifunction(motion=[-1.4], motion_cap=6, lift=-350)
    claw(250) # Pin 1 Placed
    multifunction(motion=[-16], motion_cap=7)
    multifunction(rotate=-45)
    multifunction(motion=[26.1], motion_cap=4, lift=-800, pause=0)
    claw(150) # Pin 2 Grabbed
    multifunction(lift=200)
    multifunction(motion=[6.9], motion_cap=5, lift=650)
    multifunction(rotate=135, rotate_cap=4, pause=0)
    multifunction(motion=[9999], motion_cap=6, lift=450, pause=0)
    multifunction(motion=[-1], motion_cap=4)
    multifunction(lift=-900, pause=0)
    claw(250) # Pin 2 Placed
    multifunction(motion=[-16], motion_cap=8, lift=-500)
    multifunction(rotate=-45, rotate_cap=6)
    multifunction(motion=[26.5], motion_cap=6, pause=0)
    claw(150) # Pin 3 Grabbed
    multifunction(motion=[7], motion_cap=6, lift=1300)
    multifunction(rotate=135, rotate_cap=8)
    multifunction(motion=[999], motion_cap=4, lift=650, pause=0)
    multifunction(motion=[-1], motion_cap=6, lift=-100)
    claw(500) # Pin 3 Placed

    for cycle in range(2):
        multifunction(motion=[-9999], motion_cap=5, lift=-9999)
        multifunction(motion=[5], motion_cap=6)
        multifunction(rotate=-90, rotate_cap=5)
        multifunction(motion=[18.5 - (cycle)], motion_cap=4)
        claw(500)
        multifunction(lift=400, pause=0)
        multifunction(motion=[-14], motion_cap=6)
        multifunction(rotate=90, rotate_cap=5)
        multifunction(lift=1050)
        multifunction(motion=[9999], motion_cap=4, lift=1000 + (500 * cycle), lift_cap=5)
        multifunction(lift=-100, pause=0)
        claw(500)

    multifunction(motion=[-12], motion_cap=4, lift=-750)
    multifunction(rotate=45)
    multifunction(motion=[40], lift=-1100)
"""

def user_control():
    global data, t_data
    CTRL.buttonR1.pressed(chainbar)
    CTRL.buttonR2.pressed(claw)
    CTRL.buttonX.pressed(givemedata)
    start_time = brain.timer.time(MSEC)

    vibrations = [30, 20, 5, 4, 3, 2, 1]
    base = I.rotation()#bases = [I.rotation()]

    brain.sdcard.savefile("data.txt")

    while True:
        iter_time = brain.timer.time(MSEC)

        speedz = z_fix(CTRL.axis3.position())
        speedx = x_fix(CTRL.axis4.position())
        speedr = CTRL.axis1.position()

        if speedr != 0:
            base = I.rotation()
            Aligner.reset()

        #speedz = -20

        correction = Aligner.calculate(I.rotation() - base, 0.002)
        if type(correction) == int:
            speedr -= correction

        if not SAFE and getdata:
            L.spin(FORWARD, speedz + speedr, PERCENT)
            R.spin(FORWARD, speedz - speedr, PERCENT)

            TL.spin(FORWARD, speedz + speedx + speedr, PERCENT)
            BL.spin(FORWARD, speedz - speedx + speedr, PERCENT)

            TR.spin(FORWARD, speedz - speedx - speedr, PERCENT)
            BR.spin(FORWARD, speedz + speedx - speedr, PERCENT)

        for M in [A, B]:
            if CTRL.buttonL1.pressing():
                M.spin(FORWARD, 75, PERCENT)
                chainbar(1)
            elif CTRL.buttonL2.pressing():
                M.spin(REVERSE, 75, PERCENT)
            else:
                M.stop(HOLD)

        if getdata and brain.sdcard.is_inserted():
            brain.sdcard.appendfile("data.txt", bytearray(str(round(I.rotation(), 1)) + "\n", "utf-8"))

        watch = brain.timer.time(MSEC) - start_time

        if abs(vibrations[0] - watch) <= 2:
            CTRL.rumble(".")
            vibrations.pop(0)

        while brain.timer.time(MSEC) < iter_time + 2:
            pass 

def temp():
    while True:
        mtemps = [TL.temperature(), BL.temperature(), A.temperature(),
                  TR.temperature(), BR.temperature(), B.temperature()]
        screen_status(".         FR BK LI", "\n",
                      "LEFT   ", mtemps[0], mtemps[1], mtemps[2], "\n",
                      "RIGHT ", mtemps[3], mtemps[4], mtemps[5])
        for temp in mtemps:
            if temp >= 55:
                CTRL.rumble("...")
                break
        wait(1000)

#----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

claw()
I.calibrate() #Calibrate Inertial sensor
while I.is_calibrating():
    screen_status("Calibrating")
    wait(100)
screen_status("Calibration Complete")
Thread(temp)

comp = Competition(user_control, autonomous)
brain.screen.clear_screen()
