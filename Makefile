# ROBT402 Option 1 - self-balancing robot (Raspberry Pi 5)
# Needs lgpio:  sudo apt install liblgpio-dev
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -pthread
CFLAGS   = -O2 -Wall

OBJS = balance_robot.o controller.o params.o lsm6ds33.o motor_driver.o encoders.o I2CDevice.o MadgwickAHRS.o

balance_robot: $(OBJS)
	g++ $(CXXFLAGS) $^ -llgpio -lm -o $@

MadgwickAHRS.o: MadgwickAHRS.c MadgwickAHRS.h
	gcc $(CFLAGS) -c $< -o $@

balance_robot.o: balance_robot.cpp controller.h params.h robot_hw.h encoders.h lsm6ds33.h motor_driver.h rp1_gpio.h MadgwickAHRS.h I2CDevice.h
controller.o: controller.cpp controller.h params.h robot_hw.h
params.o: params.cpp params.h
lsm6ds33.o: lsm6ds33.cpp lsm6ds33.h I2CDevice.h
motor_driver.o: motor_driver.cpp motor_driver.h
encoders.o: encoders.cpp encoders.h
I2CDevice.o: I2CDevice.cpp I2CDevice.h

%.o: %.cpp
	g++ $(CXXFLAGS) -c $< -o $@

clean:
	rm -f *.o balance_robot
