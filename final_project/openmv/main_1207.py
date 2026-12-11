import image, csi, ustruct, pyb, time, display, math

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.RGB565)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)
csi0.auto_gain(False, gain_db=15.4801)  # NK: gain Nick tuned the thresholds at (threshold_test.py)
csi0.auto_whitebal(False)

lcd = display.SPIDisplay()

uart = pyb.UART(3)
uart.init(115200, bits=8, parity=None)
threshold1 = (10, 80, -86, -22, 14, 60)   # NK: green golf ball v2 (ball, must stay threshold1)
threshold2 = (30, 100, 20, 127, -30, 127) # NK: pink hole v1 (hole, must stay threshold2)
# Packets to Send
blob_packet = '<fff'
# Fourth degree polynomial line of best fit
# ball_fourth = 5.560131182438e-14 * y**4 - 9.855606259044e-10 * y**3 + 6.333867713529e-06 * y**2 - 0.01922600277846 * y + 33.02449706429
ball_k = 18.21
ball_c = -0.0744 - 0.0554
hole_k = 6.363
hole_c = -0.0777

# Setup RED LED for easier debugging
red_led = pyb.LED(1)
green_led = pyb.LED(2)
blue_led = pyb.LED(3)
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
    #roi is Region of Interest  (x,y,w,h) x,y is 0,0 at the Left, Top corner.  x is columns
    # y is rows.  w = width is postive to the right, h = height is positive down.
    # only pixels within the roi are processed.  So (0,60,160,60) only processes the bottom
    # half of the 160X120 image.  You can change this to process more or less of the image
    # blobs1 = img.find_blobs([threshold1], roi=(0,120,320,120), pixels_threshold=200, area_threshold=200)
    # blobs2 = img.find_blobs([threshold2], roi=(0,120,320,120), pixels_threshold=200, area_threshold=200)

    blobs1 = img.find_blobs([threshold1], pixels_threshold=200, area_threshold=2000) # NK: Removed Region of Interest (ROI)
    blobs2 = img.find_blobs([threshold2], pixels_threshold=200, area_threshold=2000) # NK: Now uses full frame for blob sensing
    #ball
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
                # dist1 = ball_k/math.sqrt(a) + ball_c - 0.04572
                #NK: The following equation is within .2" on all seeable d
                dist1 = 5.560131182438e-14 * a**4 - 9.855606259044e-10 * a**3 + 6.333867713529e-06 * a**2 - 0.01922600277846 * a + 33.02449706429 + .4
                print("ball dist:", dist1)
                x_cnt = float(b.cx)
                y_cnt = float(b.cy)
                # print(b.cx,b.cy)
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
    #hole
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
                # dist2 = hole_k/pow(a, 1.0/3.0) - hole_c
                dist2 = 7.778203837396425e-16 *a**4 + -3.4182843425438096e-11 *a**3 + 5.248339316999708e-07 *a**2 + -0.004011710176759947 *a + 22.289934890266228
                print("dist2:", dist2)
                # print("hole area:", a)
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
    #print(clock.fps())              # Note: OpenMV Cam runs about half as fast when connected
