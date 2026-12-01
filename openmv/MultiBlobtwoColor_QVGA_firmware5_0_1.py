import image, csi, ustruct, pyb, time, display, math

<<<<<<< HEAD:openmv/MultiBlobtwoColorwithLCD_firmware4_5_3.py
import image, csi, ustruct, pyb, time, display


csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.RGB565)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)
csi0.auto_gain(False)  # must be turned off for color tracking
csi0.auto_whitebal(False)  # must be turned off for color tracking
=======
csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.RGB565)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)
csi0.auto_gain(False, gain_db=11.4801)
csi0.auto_whitebal(False)

>>>>>>> 38c1525c90d45f0558f571f3cc00f68d4f29b859:openmv/MultiBlobtwoColor_QVGA_firmware5_0_1.py
lcd = display.SPIDisplay()

uart = pyb.UART(3)
uart.init(115200, bits=8, parity=None)
threshold2 = (30, 100, 15, 127, 15, 127) # General red blob
threshold1 = (10, 80, -85, -40, 35, 60)  # Green Golf Ball
# Packets to Send
blob_packet = '<fff'

# Setup RED LED for easier debugging
red_led   = pyb.LED(1)
green_led = pyb.LED(2)
blue_led  = pyb.LED(3)
clock = time.clock()                # Create a clock object to track the FPS.
framecount = 0
toggle = 0
offcount = 0

while True:
    clock.tick()                    # Update the FPS clock.
    if framecount % 2 == 0:
        if toggle == 0:
            blue_led.on()
            toggle = 1
            offcount = 0
        else:
            blue_led.off()
            offcount = offcount + 1
            if offcount == 20:
                toggle = 0
                offcount = 0
    framecount = framecount + 1
    img = csi0.snapshot()
<<<<<<< HEAD:openmv/MultiBlobtwoColorwithLCD_firmware4_5_3.py

    blobs1 = img.find_blobs([threshold1], roi=(0,120,320,120), pixels_threshold=200, area_threshold=200)
    blobs2 = img.find_blobs([threshold2], roi=(0,120,320,120), pixels_threshold=200, area_threshold=200)
=======
    #roi is Region of Interest  (x,y,w,h) x,y is 0,0 at the Left, Top corner.  x is columns
    # y is rows.  w = width is postive to the right, h = height is positive down.
    # only pixels within the roi are processed.  So (0,60,160,60) only processes the bottom
    # half of the 160X120 image.  You can change this to process more or less of the image
    blobs1 = img.find_blobs([threshold1], roi=(0,120,320,120), pixels_threshold=5, area_threshold=20)
    blobs2 = img.find_blobs([threshold2], roi=(0,120,320,120), pixels_threshold=5, area_threshold=20)
>>>>>>> 38c1525c90d45f0558f571f3cc00f68d4f29b859:openmv/MultiBlobtwoColor_QVGA_firmware5_0_1.py

    if blobs1:
        blob1_sort = sorted(blobs1, key = lambda b: b.pixels, reverse=True)
        blob1_largest = blob1_sort[:3]
        blobs1_found = len(blob1_largest)

        msg = "**".encode()
        uart.write(msg)
        for i in range(3):
            if i < blobs1_found:
                b = blob1_largest[i]
                a = float(b.area)
                x_cnt = float(b.cx)
                y_cnt = float(b.cy)
<<<<<<< HEAD:openmv/MultiBlobtwoColorwithLCD_firmware4_5_3.py
=======
                #print(b.cx,b.cy)
>>>>>>> 38c1525c90d45f0558f571f3cc00f68d4f29b859:openmv/MultiBlobtwoColor_QVGA_firmware5_0_1.py
                img.draw_rectangle(b[0:4]) # rect on x,y,w,h
                img.draw_cross((b.cx, b.cy))
            else:
                a = 0.0
                x_cnt = 0.0
                y_cnt = 0.0

            # Send the blob area and centroids over UART
            b = ustruct.pack(blob_packet, a, x_cnt, y_cnt)
            uart.write(b)
    else:  # nothing found
        msg = "**".encode()
        uart.write(msg)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)

    if blobs2:
        blob2_sort = sorted(blobs2, key = lambda b: b.pixels, reverse=True)
        blob2_largest = blob2_sort[:3]
        blobs2_found = len(blob2_largest)

        msg = "*!".encode()
        uart.write(msg)
        for i in range(3):
            if i < blobs2_found:
                b = blob2_largest[i]
                a = float(b.area)
                x_cnt = float(b.cx)
                y_cnt = float(b.cy)
                img.draw_rectangle(b[0:4]) # rect on x,y,w,h
                img.draw_cross((b.cx, b.cy))
            else:
                a = 0.0
                x_cnt = 0.0
                y_cnt = 0.0

            # Send the blob area and centroids over UART
            b = ustruct.pack(blob_packet, a, x_cnt, y_cnt)
            uart.write(b)
            print(b)
    else:  # nothing found
        msg = "*!".encode()
        uart.write(msg)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)
        b = ustruct.pack(blob_packet, 0.0, 0.0, 0.0)
        uart.write(b)
    #roi is left, top, width, height
    lcd.write(img, roi=(96,80,128,160)) # display the image to lcd only middle 128 cols by 160 rows.
    print(clock.fps())              # Note: OpenMV Cam runs about half as fast when connected
