# An HDMI Interface for Vintage HP-86B Computers

The HP-86B has a composite video output with a monochrome NTSC signal and a refresh rate of 60 Hz. Its timing and format differ slightly from the NTSC standard. Commercially available composite-to-HDMI adapters are often unable to process the signal correctly, causing the first column and one line to be missing.

This adapter consists of a Raspberry Pi Pico 2 and an [`Adafruit DVI Sock HDMI`](https://www.adafruit.com/product/5957) breakout board. The Pico connects through a 74LVC245 buffer to four TTL signals on the computer's main board:

- Pixel clock (MCLK)
- Pixel data (QH)
- Horizontal sync
- Vertical sync

The 74LVC245 shifts the signal levels to 3.3 V. The 74LVC245 can be omitted if the Pico is powered from the HP-86B's +5V rail (Variant B in the documentation/schematic). Thanks to Russell.

The Pico firmware samples the video signal, stores it frame by frame, and sends it to the HDMI output as a standard 640 × 480, 60 fps video stream. The color can be set in the source code; default values for white, phosphor green, and amber are provided.

The repository contains `hp86b_hdmi.c`, `hp86b_capture.pio`, and `CMakeLists.txt` for use with Visual Studio Code and the Raspberry Pi Pico VS Code Extension. You also need the [`pico_hdmi`](https://github.com/fliperama86/pico_hdmi) library. The executables `hp86b_hdmi_<color>.uf2` can be downloaded directly to the Pico. 

The file `HP86B_HDMI_Interface_Documentation.doc` contains all the details and references.

Here is the prototype assembly. I will add a picture of the final assembly once it is complete.

<img width="640" height="480" alt="Prototype assembly" src="https://github.com/user-attachments/assets/d9ae4fa8-d80a-440f-8ba2-98ac226efc71" />

The output is sharp and stable:

<img width="2856" height="2142" alt="Sharp and stable HDMI output" src="https://github.com/user-attachments/assets/cd89b2ec-09d5-4aeb-a245-844315dc886a" />

Graph mode works as well:

<img width="640" height="480" alt="HP-86B graph mode output" src="https://github.com/user-attachments/assets/ddc10d09-82d2-4d14-b151-9ed3a90a4d83" />

<img width="640" height="480" alt="HP-86B graph mode output" src="https://github.com/user-attachments/assets/0bfc9542-84dc-4d99-8341-0e224b5a71a4" />

This was my first project using Claude Code, and I am blown away. Omitting some side discussions, the steps were: 

I described the problem in a few lines, and Claude asked for details about the video signal. I sent a screenshot of the timing diagram from the computer's manual.

Claude evaluated the possibility of processing the composite video signal and concluded that it would be easier to sample the digital signals directly from the main board. I sent a hand-drawn schematic of the HP-86B that I found online, and Claude asked whether I had an oscilloscope available to measure some of the signals and their timing.

After I sent photos of the oscilloscope screen showing the requested timing information, Claude put together test code for the Pico to sample and analyze the signals. After two iterations, the sampling was perfect, and Claude generated the final firmware and documentation.
