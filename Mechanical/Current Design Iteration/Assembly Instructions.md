# Assembly Instructions
![Overall exploded view of the assembly](<Overall Exploded View.png>)

## Mechanical Assembly

### Assembling the Ball Joints
For each ball joint (3 total):
1. Place the ball into the main body of the socket.
2. Screw the socket lid onto the main socket body, ensuring the shaft of the ball is pointing through the hole in the lid.

![Ball Joint exploded view](<Triangle Assembly/Ball Joint Exploded View.png>)

### Assembling the Actuators
For each actuator (3 total): 
1. Place the PCB into the bottom enclosure cavity. The ESP32 should be facing towards the rack-and-pinion side.
2. Use the M3 bolts and locking nuts to hold the PCB in place. The tops of the bolts should lie flush with the bottom of the enclosure.
3. Place the rack (linear) gear into the enclosure, with the square stub facing upwards. The rack should be able to slide freely.
4. Use 4 M2.5 short screws (16mm length) to screw the pinion gear (round) into the BLDC motor. 
5. Use 4 M2.5 long screws (25mm length) to screw the BLDC motor into the enclosure, so that the pinion and rack gears are able to mesh properly. Ensure that the screws are screwed into the back of the motor body and not into the encoder PCB.

Caution: Ensure no wires are caught in the mechanical assembly while screwing in the motor.

![BLDC actuator exploded view](<BLDC Design/BLDC Exploded View.png>)

![BLDC actuator back screws](<BLDC Design/BLDC Back Screws View.png>)

## Electrical Assembly

### Assembling the Power Distribution Board
1. Take the 12V supply and plug it into the side of the board that says "12V Input"
2. Plug in the 2-pin receptacle from the Motor PCB Board with the label "12V" into the power distribution board

![Power Distribution Board image](<../../Electrical/Power Distribution Board/Power Distribution Board Image.png>)

### Assembling the Motor Intergration Board
1. There are 2 different plugs coming from the motor that must be plugged into the motor board.
2. Mate the 4-pin plug to the 4-pin connector that has the labels "SCL, SDA, 3V3, GND"
3. Mate the 3-pin plug to the 3-pin connector that has the labels "M3, M2, M1"

![Motor Integration Board image](<../../Electrical/ESP32 Mounting Board/Motor Integration Board Image.png>)

### Assembling the Full Assembly 
1. Attach one ball joint to the rack stub of each actuator. They should mate snugly.
2. Attach the triangular tile to the square top stub of each ball joint. They should also mate snugly.
