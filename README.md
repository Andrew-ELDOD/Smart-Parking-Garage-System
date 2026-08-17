# Smart-Parking-Garage-System
This project implements a Smart Parking Garage Gate System on the Texas Instruments Tiva-C 
TM4C123GH6PM microcontroller, using FreeRTOS as the underlying real-time operating system. 
The firmware emulates an automated parking-garage barrier that can be commanded from two 
independent control panels — a driver-side panel and a security panel — while honoring safety 
interlocks (obstacle detection and end-of-travel limit switches). 
Because the build is a software simulation rather than a real motor system, the “mechanical” limits 
of the gate are simulated by pushbuttons: pressing the Open-Limit button represents the gate 
having reached the fully-open position, and likewise for the Closed-Limit and Obstacle buttons. 
The TExaS simulator on Keil µVision was used to evaluate every test case in a deterministic, 
repeatable manner. The system simulates an automated parking gate with: 
• Apply real-time operating-system concepts in a multitasking embedded design. 
• Use FreeRTOS synchronization primitives — tasks, queues, semaphores and mutexes 
— appropriately and without race conditions. 
• Implement a deterministic finite-state machine governing physical gate behaviors. 
• Enforce safety interlocks: obstacle reversal, limit-switch stop, and conflicting-input safe 
stop. 
• Provide an arbitration policy that gives the security panel priority over the driver panel 
when both are active.
