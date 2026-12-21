# Overview
This project aims to update the signal modulation code being uploaded to a Raspberry Pi 2 Pico. The primary goal is to shift the signal radius 180 degrees from the front to the sides in order to prove we can programmatically manipulate the antenna beam, so we can boost the signal in a desired angle relative to a fixed receiver location.

# Modified Files
Many of the files were provided from the course, but the bulk of the logic is in `project_pic_libs/backscatter.c`, where we can edit and manipulate the handwritten PIO code in order to create the modified signal.

# TODOs
As it stands, the initial 180 phase shift is complete, but it remains unsolved how to do an N-degree shift programmatically.
