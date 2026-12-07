# strover
A rover made from straws

`strover_schematics.pdf` is the file with the circuit.

# What the project is
It is basically a tiny rover/car which... roams around. oh and it's completely build using straws as base.

# Why?
1. We were given straws during talentease class and asked to making something creative so I had an excess of straws and a burning desire to make a robot
2. Why not?
3. What's a better reason than why not

# What it uses (component list/BOM)
1. Raspberry Pi Pico
2. MPU6050
3. L298N Motor Driver (inefficient but that's what I had on hand)
4. LM2596 Buck
5. Motors
6. Straws. Exactly 14 of them.

# How do I make it tooooo
1. Build the circuit according to the given schematic.
2. You can use anything as a base but make sure the MPU6050 is at the dead centreof the frame
3. Flash the pico with micropython and using thonny move `code/robot.py` in the repo to `main.py` on the pico
4. Connect another HC12 to a raspberry pi on UART0 with serial enabled and run `code/robot_controller.py`

# Current status
It works and that's all that matters

# AI Declaration 
The code in the `code` directory has been ported from code I've used for a previous 4WD rover (which was cooler, had cameras and stuff) which was written using AI back then. So no part of porting if the code or handling the code has been recorded in the time taken to build.
