# An HDMI interface for a vintage HP-86B computer

The HP-86B has a composite video output with a monochrome NTSC signal with a refresh rate of 60Hz. The timing and format slightly differs from the NTSC 
standard. Commercially available composite-to-hdmi adapters are often not able to process the signal and the first column and one line is missing.

This adapter consists of a Paspberry Pi Pico 2 and an AdaFruit "DVI Sock" HDMI breakout. The Pico connects via an 74LVC245 buffer to four TTL signals on the computer's main board:
pixel clock (MCLK), pixel data (QH), horizontal and vertical sync. The 74LVC245 shifts the signal level to 3.3V for the PICO. The Pico firmware samples the video signal,
stores a frame, and sends it to the HDMI output as a standard 640x480 60fps videostream. The color can be set in the source code; defaults for white, phosphor green and amber are listed.

The repository contains hp86b_hdmi.c, hp86b_capture.pio and CMakeLists.txt for VSC using the Raspberry Pi Pico VS Code Extension. In addition you need the https://github.com/fliperama86/pico_hdmi library.
The executable hp86b_hdmi.uf2 can be downloaded directly to the Pico. HP86B_HDMI_Interface_Documentation.doc contains all details and references.

Here the prototype assembly. I will add a picture of the final assembly once done.

<img width="640" height="480" alt="IMG_3033" src="https://github.com/user-attachments/assets/d9ae4fa8-d80a-440f-8ba2-98ac226efc71" />

The output is sharp and stable:

<img width="2856" height="2142" alt="IMG_3034" src="https://github.com/user-attachments/assets/cd89b2ec-09d5-4aeb-a245-844315dc886a" />

Graph mode works as well:

<img width="640" height="480" alt="IMG_3025" src="https://github.com/user-attachments/assets/ddc10d09-82d2-4d14-b151-9ed3a90a4d83" />
<img width="640" height="480" alt="IMG_3028" src="https://github.com/user-attachments/assets/0bfc9542-84dc-4d99-8341-0e224b5a71a4" />

This was my first project using Claude Code, and I am blown away. I described the problem in a few lines; Claude asked for details about the video signal and I sent a screenshot of the timing diagram from the computer's manual. 
Claude evaluated processing the composite video signal and concluded that it will be easier to sample the digital signals from the main board directly. I sent a hand-drawn schematic of the HP-86B from the web, and Claude
asked me, if I have an oscilloscope available to measure some signals an timings. After sending just photos of the oscilloscope screen with the requested timing, Claude put together a test code for the pico to sample and analyze the signals. 
After two iterations, the sampling was perfect and Claude generated the final firmware and and the documentation.
