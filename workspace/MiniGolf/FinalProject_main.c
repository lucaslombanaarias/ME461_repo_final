// #############################################################################
//  FILE:   FinalProject_main.c
//
//  TITLE:  MiniGolf final project (Dan's final-project starter plus the team's MiniGolf code)
// #############################################################################

// Included Files
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include "F28x_Project.h"
#include "driverlib.h"
#include "device.h"
#include "F28379dSerial.h"
#include "LEDPatterns.h"
#include "song.h"
#include "dsp.h"
#include "fpu32/fpu_rfft.h"
#include "xy.h"
#include "F28379dCAN.h"
#include "ME461Functions.h"

#define PI 3.1415926535897932384626433832795
#define TWOPI 6.283185307179586476925286766559
#define HALFPI 1.5707963267948966192313216916398
// The Launchpad's CPU Frequency set to 200 you should not change this value
#define LAUNCHPAD_CPU_FREQUENCY 200

// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void);
__interrupt void ADCA_ISR (void);
__interrupt void ADCD_ISR (void);

int16_t adcd0result = 0;
int16_t adcd1result = 0;
float adcd0volts = 0;
float adcd1volts = 0;
int32_t numADCDcalls = 0;

void setupSpib(void);

int32_t song_index = 0;

extern uint32_t dis_1;
extern uint32_t dis_3;
extern uint32_t measure_status_1;
extern uint32_t measure_status_3;

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
int32_t numADCAcalls = 0;

extern uint32_t numRXA;
extern uint32_t numRXB;
extern uint32_t numRXC;
extern uint32_t numRXD;

uint16_t UARTPrint = 0;

int16_t adca0result = 0;
int16_t adca1result = 0;
float joy0 = 0;
float joy1 = 0;

int16_t accelx_raw = 0;
int16_t accely_raw = 0;
int16_t accelz_raw = 0;
int16_t gyrox_raw = 0;
int16_t gyroy_raw = 0;
int16_t gyroz_raw = 0;
float accelx = 0;
float accely = 0;
float accelz = 0;
float gyrox = 0;
float gyroy = 0;
float gyroz = 0;
float accelx_offset = 0;
float accely_offset = 0;
float accelz_offset = 0;
float gyrox_offset = 0;
float gyroy_offset = 0;
float gyroz_offset = 0;
float accelzBalancePoint = -.76; // for segbot
uint16_t temp = 0;
int16_t doneCal = 0;
float tilt_value = 0;
float tilt_array[4] = {0, 0, 0, 0};
float gyro_value = 0;
float gyro_array[4] = {0, 0, 0, 0};
float LeftWheel = 0;
float RightWheel = 0;
float LeftWheelArray[4] = {0, 0, 0, 0};
float RightWheelArray[4] = {0, 0, 0, 0};
// Kalman Filter vars
float T = 0.001; // sample rate, 1ms
float Q = 0.01;  // made global to enable changing in runtime
float R = 25000; // 50000;
float kalman_tilt = 0;
float kalman_P = 22.365;
int16_t numSPIBcalls = -1;
float pred_P = 0;
float kalman_K = 0;
int32_t LEDBlinkCount = 0;
int16_t calibration_state = 0;
int32_t calibration_count = 0;
float LeftWheel_1 = 0;
float RightWheel_1 = 0;
float uLeft = 0;
float uRight = 0;
float turn = 0;
float RightDistance = 0;
float FrontDistance = 0;
float e_turn = 0;

float eLeft_K = 0;
float Vref = 0;
float VLeftK = 0;
float ILeft_K = 0;
float ILeft_K1 = 0;
float eLeft_K1 = 0;
float eRight_K = 0;
float VRightK = 0;
float IRight_K = 0;
float IRight_K1 = 0;
float eRight_K1 = 0;
float K_p = 3.0;
float K_i = 25.0;

float Rwh = (0.119 / 2); // meters
float Wr = 0.173; // meters
//LLA: pose. Heading comes from the gyro (yaw, Dan's code) plus bearing_offset from the wall re-zero.
//Arena frame: origin = start corner, +x along the first lane, +y to the robot's left. Meters, radians (bearing + = CCW)
float x = 0; //robot center (m)
float y = 0;
float bearing = 0; //heading (rad) = yaw + bearing_offset
float xdot = 0; //robot speed in x and y (m/s)
float ydot = 0;
float xdot_1 = 0; //same, 4 ms ago
float ydot_1 = 0;
float distright = 0; //right sensor reading (mm)
float distfront = 0; //front sensor reading (mm)
float KPturn = 3.0; //turn gain of the wheel PI: how hard the wheels correct to make the commanded turn

float printPY1 = 0;
float printPY2 = 0;
float printPY3 = 0;
float printPY4 = 0;
float printPY5 = 0;
float printPY6 = 0;
float printPY7 = 0;
float printPY8 = 0;

extern uint16_t NewPYData;
extern float fromPYvalues[PYNUM_TOFROM_FLOATS];
extern PYSendFloats_t DataToPython;
extern char PYsenddata[PYNUM_TOFROM_FLOATS * 4 + 2];
extern uint16_t newLinuxCommands;
extern float LinuxCommands[CMDNUM_FROM_FLOATS];


float compass_angle = 0.0;
// float max_mx = 53;
// float min_mx = -92;
// float max_my = 73;
// float min_my = -86;
// float max_mz = 273;
// float min_mz = 125;

float mx_offset = (56 + -56) / 2.0; //(max_mx + min_mx)/2.0
float my_offset = (110 + -3) / 2.0; // (max_my + min_my)/2.0
float mz_offset = 0;                //(273 + 125)/2.0; // (max_mz + min_mz)/2.0

int16_t mx_raw = 0;
int16_t my_raw = 0;
int16_t mz_raw = 0;

float mx = 0;
float my = 0;
float mz = 0;

float yawrate = 0.0;
float yaw = 0;
float yaw_1 = 0;
float yawrate_1 = 0;

extern uint16_t NewCAMDataThreshold1;  // Flag new data
extern float fromCAMvaluesThreshold1[CAMNUM_FROM_FLOATS];
extern uint16_t NewCAMDataThreshold2;  // Flag new data
extern float fromCAMvaluesThreshold2[CAMNUM_FROM_FLOATS];
extern CAMRecFloats_t DataFromCameraThreshold1;
extern CAMRecFloats_t DataFromCameraThreshold2;

uint16_t RobotStateLEDDisplayCount = 0;
int16_t pastRobotStateForLEDDisplay = 0;

//BEGIN motion declarations ---------- path planning / motion (Lucas). Bodies at the end of the file.
//what a motion function (turnTo, goToPoint, sweepStep, ...) returns each tick:
#define MOTION_RUNNING 0       //still moving, call it again next tick
#define MOTION_DONE    1       //reached its goal and stopped, move on to the next step
#define MOTION_BLOCKED 2       //wall in the way (go to point) / no room for another lane (sweep)
#define ARENA_X      3.175   //arena inside length along the lanes (m), 125 in
#define ARENA_Y      3.3528  //arena inside width across the lanes (m), 11 ft

//LLA: tuning values. The GUI can set drive_speed, Kh, turn_max, KPturn, goal_tol and wall_stop_mm while driving.
float drive_speed = 0.25;      //cruise speed (m/s)
float Kh = 0.6;          //heading gain: how hard it steers toward the target heading
float turn_max = 0.25;   //largest turn the motion functions can command (m/s)
float lane_width = 0.30;     //lane spacing (m), set from the camera footprint
float wall_stop_mm = 250.0;   //stop this far from the front wall (mm)
float goal_tol = 0.05;        //goToPoint counts as arrived within this distance of the goal (m)
float goal_near = 0.12;       //goToPoint stops steering and drives straight in within this distance of the goal (m)
float front_sensor_offset = 0.051; //front sensor ahead of robot center (m), 2 in
float right_sensor_offset = 0.1016; //right sensor right of robot center (m), 4 in
float right_sensor_angle = 0.7854;  //right sensor points this far right of straight ahead (rad), 45 deg
float sensor_bias_mm = 25.0;        //both distance sensors read this much too long (mm)
float x_start = 0.20;         //start pose of robot center (m)
float y_start = 0.20;
float bearing_offset = 0.0; //added to yaw to get bearing; set at the start pose and by the right-wall re-zero
float setup_x = 0.0;  //setupPoint() writes the spot to stand (m) here
float setup_y = 0.0;
float setup_h = 0.0;  //heading to face there (rad)
int16_t sweep_phase = 0;    //sweep: 0 lane, 1 wall re-zero, 2 U-turn, 3 done
int16_t lane = 0;        //sweep lane (even = +x, odd = -x) //This is laneNum
int16_t maxLane = 8; //G: this limits the num of lanes in case sweep finds nothing

extern float ball_x, ball_y, hole_x, hole_y; //Grace's globals (defined below SWI_isr), filled by vision
//LLA: camera blobs, filled by readCamera() every tick. Image is 320 x 240 (QVGA); the OpenMV script (openmv/main.py)
//LLA: only searches the bottom half, rows 120-239
float ball_area = 0.0;  //largest ball blob in the newest packet: area (pixels), 0 = not in that packet
float ball_col = 0.0;   //column of its center, 0 = left edge, 319 = right edge (kept from the last packet that saw it)
float ball_row = 0.0;   //row of its center, 120-239; bigger row = closer to the robot
int16_t ball_count = 0; //packets in a row that saw the ball
int16_t ball_miss = 0;  //packets in a row that did not see it
int16_t ball_seen = 0;  //1 = ball found (cam_frames packets in a row saw it), back to 0 after cam_frames misses in a row
int16_t ball_age = 0;   //ticks since the last ball packet arrived
float hole_area = 0.0;  //same for the hole color
float hole_col = 0.0;
float hole_row = 0.0;
int16_t hole_count = 0;
int16_t hole_miss = 0;
int16_t hole_seen = 0;
int16_t hole_age = 0;
int16_t cam_frames = 3;    //packets in a row needed to change seen
int16_t cam_timeout = 50;  //no packet for this many ticks (50 x 4 ms = 200 ms) = camera unplugged/stuck, so seen = 0
//LLA: camera turn + locate tuning values (centerBlob, rowToDist, locateBall, locateHole)
float Kcam = 0.002;          //camera turn gain (m/s per column): how hard it turns toward the blob
float cam_center_col = 160.0; //image column that is straight ahead of the robot (middle of the 320 columns)
float cam_deadband = 6.0;    //counts as centered within this many columns
float cam_row0 = 96.0;       //row where the floor would be infinitely far (horizon). Placeholder, not measured yet (Lab 7 Ex 4)
float cam_k = 28.0;          //distance scale (m x rows). Placeholder, not measured yet (Lab 7 Ex 4)
float cam_dist_max = 2.0;    //farthest distance rowToDist returns (m)
float cam_offset = 0.10;     //camera lens ahead of robot center (m). Not measured yet

//each function is described above its body at the end of the file
float clampf(float v, float lo, float hi);
float wrapAngle(float a);
void fixFromWall(float a, float d);
float distToWallAhead(float a);
void readCamera(void);
void stopRobot(void);
void driveHeading(float heading, float speed);
int16_t turnTo(float heading);
int16_t driveToWall(float heading, float speed, float stop_mm);
int16_t uTurn(float lane_heading, float lane_w);
int16_t goToPoint(float xg, float yg, float speed);
float setupPoint();
int16_t sweepStep(void);
void sweepReset(void);
void rezeroFrontWall(float heading);
void rezeroRightWall(float heading, float win);
int16_t centerBlob(float col, int16_t seen);
float rowToDist(float row);
void locateBall(void);
void locateHole(void);
 //END motion declarations ----------------------------------------------------------------------

//STATE MACHINE VARIABLES + FNs: --------------------
typedef enum {
	 SWEEP = 10,
	 HOME = 20, 
	 POSITION = 30,  
     STOPPED = 4,
} RobotState;

RobotState curr_state = SWEEP; // GC: Start at initial state 
void runRobotSweep(void);
void runRobotHome(void);
void runRobotPosition(void);

// adca1 pie interrupt
__interrupt void ADCA_ISR(void) {
    adca0result = AdcaResultRegs.ADCRESULT0;
    adca1result = AdcaResultRegs.ADCRESULT1;

    // Here covert ADCIND0 to volts
    joy0 = adca0result * (3.0 / 4096.0);
    joy1 = adca1result * (3.0 / 4096.0);

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPIFFRX.bit.RXFFIL = 12;
    SpibRegs.SPITXBUF = 0xBA00;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;

    numADCAcalls++;
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void main(void) {
    // PLL, WatchDog, enable Peripheral Clocks
    // This example function is found in the F2837xD_SysCtrl.c file.
    InitSysCtrl();

    InitGpio();

    SetME461Gpios();
    
    // Initialize the CAN controller
    InitCANB();

    // Clear all interrupts and initialize PIE vector table:
    // Disable CPU interrupts
    DINT;

    // Initialize the PIE control registers to their default state.
    // The default state is all PIE interrupts disabled and flags
    // are cleared.
    // This function is found in the F2837xD_PieCtrl.c file.
    InitPieCtrl();

    // Disable CPU interrupts and clear all CPU interrupt flags:
    IER = 0x0000;
    IFR = 0x0000;

    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    // This will populate the entire table, even if the interrupt
    // is not used in this example.  This is useful for debug purposes.
    // The shell ISR routines are found in F2837xD_DefaultIsr.c.
    // This function is found in F2837xD_PieVect.c.
    InitPieVectTable();

    // Interrupts that are used in this example are re-mapped to
    // ISR functions found within this project
    EALLOW; // This is needed to write to EALLOW protected registers
    PieVectTable.TIMER0_INT = &cpu_timer0_isr;
    PieVectTable.TIMER1_INT = &cpu_timer1_isr;
    PieVectTable.TIMER2_INT = &cpu_timer2_isr;
    PieVectTable.SCIA_RX_INT = &RXAINT_recv_ready;
    PieVectTable.SCIB_RX_INT = &RXBINT_recv_ready;
    PieVectTable.SCIC_RX_INT = &RXCINT_recv_ready;
    PieVectTable.SCID_RX_INT = &RXDINT_recv_ready;
    PieVectTable.SCIA_TX_INT = &TXAINT_data_sent;
    PieVectTable.SCIB_TX_INT = &TXBINT_data_sent;
    PieVectTable.SCIC_TX_INT = &TXCINT_data_sent;
    PieVectTable.SCID_TX_INT = &TXDINT_data_sent;
    PieVectTable.SPIB_RX_INT = &SPIB_isr;
    PieVectTable.EMIF_ERROR_INT = &SWI_isr;
    PieVectTable.ADCA1_INT = &ADCA_ISR;
    PieVectTable.CANB0_INT = &can_isr;
    PieVectTable.ADCD1_INT = &ADCD_ISR;

    EDIS; // This is needed to disable write to EALLOW protected registers

    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 5000);
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 150000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 20000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

    init_serialSCIA(&SerialA, 115200);
    init_serialSCIB(&SerialB, 115200);

    DELAY_US(10000);


    EPwm5Regs.ETSEL.bit.SOCAEN = 0;     // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3;    // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2;    // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1;     // Generate pulse on 1st event (�pulse� is the same as �trigger�)
    EPwm5Regs.TBCTR = 0x0;              // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0;      // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0;     // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000;            // Set Period to 1ms sample. Input clock is 50MHz.
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1;  // enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; // unfreeze, and enter up count mode

    init_EPWM2AB();
    init_EPWM8AB_RCServo();
    init_EPWM9A_Song();

    EALLOW;
    // write configurations for all ADCs ADCA, ADCB, ADCC, ADCD
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcbRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdccRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcdRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCB, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCD, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    // Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    // power up the ADCs
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    // delay for 1ms to allow ADC time to power up
    DELAY_US(1000);

    // Select the channels to convert and end of conversion flag
    // Many statements commented out, To be used when using ADCA or ADCB
    // ADCA
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2;     // SOC0 will convert Channel you choose Does not have to be A0
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99;    // sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA or another trigger you choose will trigger SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3;     // SOC1 will convert Channel you choose Does not have to be A1
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99;    // sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA or another trigger you choose will trigger SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; // set to last SOC that is converted and it will set INT1 flag ADCA1
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1;   // enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // make sure INT1 flag is cleared

    //ADCB
    // AdcbRegs.ADCSOC0CTL.bit.CHSEL = 4; //SOC0 will convert Channel you choose Does not have to be B0
    // AdcbRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcbRegs.ADCSOC0CTL.bit.TRIGSEL = 0x11; // EPWM7 ADCSOCA or another trigger you choose will trigger SOC0
    // AdcbRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //set to last SOC that is converted and it will set INT1 flag ADCB1
    // AdcbRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag, originally = 1 (need to set to 1 for non-DMA)
    // AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    // AdcbRegs.ADCINTSEL1N2.bit.INT1CONT = 1;     // Interrupt pulses regardless of flag state

    // ADCD
    AdcdRegs.ADCSOC0CTL.bit.CHSEL = 0; // set SOC0 to convert pin D0
    AdcdRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcdRegs.ADCSOC0CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA will trigger SOC0
    AdcdRegs.ADCSOC1CTL.bit.CHSEL = 1; //set SOC1 to convert pin D1
    AdcdRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcdRegs.ADCSOC1CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA will trigger SOC1
    AdcdRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //set to SOC1, the last converted, and it will set INT1 flag ADCD1
    AdcdRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    init_DACs();
    setupSpib();
    init_eQEPs();

    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.
    IER |= M_INT1;
    IER |= M_INT6;
    IER |= M_INT8; // SCIC SCID
    IER |= M_INT9; // SCIA  CANB
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;

    PieCtrlRegs.PIEIER1.bit.INTx1 = 1; // ADCA interrupt
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1; // Enable ADCD1
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1; // Enable TINT0  Timer 0
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1; // Enable SWI
    PieCtrlRegs.PIEIER6.bit.INTx3 = 1; // SPiB    
    PieCtrlRegs.PIEIER9.bit.INTx7 = 1; // Enable CANB
    CanbRegs.CAN_GLB_INT_EN.bit.GLBINT0_EN = 1; // Enable the CAN interrupt signal

    init_serialSCIC(&SerialC, 115200);
    init_serialSCID(&SerialD, 115200);

    // Enable global Interrupts and higher priority real-time debug events
    EINT; // Enable Global interrupt INTM
    ERTM; // Enable Global realtime interrupt DBGM

    SetCANMessagesForIRSensor();

    // IDLE loop. Just sit and loop forever (optional):
    while (1) {
        if (UARTPrint == 1) {
            if (ReadPushButtons() == 0x0) {
                serial_printf(&SerialA, "Ball: seen %d area %.0f col %.1f row %.1f\r\n", ball_seen, ball_area, ball_col, ball_row);
                serial_printf(&SerialA, "Hole: seen %d area %.0f col %.1f row %.1f\r\n", hole_seen, hole_area, hole_col, hole_row);
            } else if (ReadPushButtons() == 0x1) {
                serial_printf(&SerialA,"%d, %d, %d    %d, %d,%d\n\r",accelx_raw,accely_raw,accelz_raw,gyrox_raw,gyroy_raw,gyroz_raw); 
                serial_printf(&SerialA,"D1 %.3f D2 %.3f\n\r",RightDistance,FrontDistance);
                serial_printf(&SerialA,"tilt %.3f gyro %.3f Left %.3f Right %.3f\n\r", tilt_value,gyro_value,LeftWheel,RightWheel);
                serial_printf(&SerialA,"yaw for robot car %.3f\n\r", yaw);
                serial_printf(&SerialA,"x %.2f y %.2f bearing %.2f state %d\n\r", x, y, bearing, (int16_t)curr_state);
            } else if (ReadPushButtons() == 0x2) {
                serial_printf(&SerialA,"ADCA2: %.3f ADCA3: %.3f\n\r", joy0, joy1);    
                serial_printf(&SerialA,"28027ADC1Value: %d, 28027ADC2Value: %d\n\r", dan28027adc1, dan28027adc2);
            } else if (ReadPushButtons() == 0x3) {
                serial_printf(&SerialA,"PYReceive: %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n\r", printPY1, printPY2, printPY3, printPY4, printPY5, printPY6, printPY7, printPY8);
            // } else if (ReadPushButtons() == 0x4) {

            } else if (ReadPushButtons() == 0x7) {
                serial_printf(&SerialA,"Compass??????:%.3f mx:%.3f my:%.3f mz:%.3f\r\n",compass_angle,mx,my,mz);           
            } else if (ReadPushButtons() == 0x8) {      
                serial_printf(&SerialA, "D1 %ld D2 %ld\n\r", dis_1, dis_3);
                serial_printf(&SerialA, " St1 %ld St2 %ld\n\r", measure_status_1, measure_status_3);
            }
            UARTPrint = 0;
        }

    }
}

// cpu_timer0_isr - CPU Timer0 ISR
__interrupt void cpu_timer0_isr(void) {
    numTimer0calls++;

    if (ReadPushButtons() == 0x0) {
        if ((int16_t)curr_state != pastRobotStateForLEDDisplay) {
            RobotStateLEDDisplayCount = 0;
        }
        if (RobotStateLEDDisplayCount == 50) { //State Tens Digit on for .25s
            displayLEDletter(((int16_t)curr_state)/10);
        }
        if (RobotStateLEDDisplayCount == 100) { //State Ones Digit on for .25s
            displayLEDletter(((int16_t)curr_state)%10);
        }
        if (RobotStateLEDDisplayCount >= 200) { // Repeat every second
            RobotStateLEDDisplayCount = 0;
        }
        
        RobotStateLEDDisplayCount++;
    } else if (ReadPushButtons() == 0x1) {
        SetLEDsAsBits(numRXB);  //figure out Camera TX issue??
    } else if (ReadPushButtons() == 0x2) { //G: Initial state is stopped, via PB3
            curr_state = STOPPED; 
    } else {
        //curr_state = SWEEP; 
        displayLEDletter(ReadPushButtons());
    }

    pastRobotStateForLEDDisplay = (int16_t)curr_state; // check if State changes
    // Acknowledge this interrupt to receive more interrupts from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// cpu_timer1_isr - CPU Timer1 ISR
__interrupt void cpu_timer1_isr(void) {
    numTimer1calls++;

    if (song_index < SONG_LENGTH) {
        EPwm9Regs.TBPRD = songarray[song_index];
        song_index++;
    } else {
        GPIO_SetupPinMux(16, GPIO_MUX_CPU1, 0);
    }
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void) {

    numTimer2calls++;

}

int16_t spivalue1 = 0;
int16_t spivalue2 = 0;
int16_t spivalue3 = 0;
__interrupt void SPIB_isr(void) {
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    GpioDataRegs.GPASET.bit.GPIO9 = 1; // Pull CS high for DAN28027

    if (CurrentChip == MPU9250) {
        spivalue1 = SpibRegs.SPIRXBUF;
        accelx_raw = SpibRegs.SPIRXBUF;
        accely_raw = SpibRegs.SPIRXBUF;
        accelz_raw = SpibRegs.SPIRXBUF;
        spivalue2 = SpibRegs.SPIRXBUF;
        gyrox_raw = SpibRegs.SPIRXBUF;
        gyroy_raw = SpibRegs.SPIRXBUF;
        gyroz_raw = SpibRegs.SPIRXBUF;
        spivalue3 = SpibRegs.SPIRXBUF;
        mx_raw = SpibRegs.SPIRXBUF;
        my_raw = SpibRegs.SPIRXBUF;
        mz_raw = SpibRegs.SPIRXBUF;

        accelx = accelx_raw * (4.0 / 32767.0);
        accely = accely_raw * (4.0 / 32767.0);
        accelz = accelz_raw * (4.0 / 32767.0);

        gyrox = gyrox_raw * (250.0 / 32767.0);
        gyroy = gyroy_raw * (250.0 / 32767.0);
        gyroz = gyroz_raw * (250.0 / 32767.0);

        mx = (((float)(mx_raw)) * 1.0 / 1.0);
        my = (((float)(my_raw)) * 1.0 / 1.0);
        mz = (((float)(mz_raw)) * 1.0 / 1.0);

        mx = mx - mx_offset; // Add in the offset from calibration
        my = my - my_offset; // Add in the offset from calibration
        // mz = mz - mz_offset; //Add in the offset from calibration

        // Use arctan to get compass angle
        if (my < 0) {
            compass_angle = 270.0 - (((float)atan((mx / my))) * 180.0 / PI);
        } else if (my > 0) {
            compass_angle = 90.0 - (((float)atan((mx / my))) * 180.0 / PI);
        } else if ((my == 0) && (mx < 0)) {
            compass_angle = 180.0;
        }
        if ((my == 0) && (mx > 0)) {
            compass_angle = 0.0;
        }

        // Code to be copied into SPIB_ISR interrupt function after the IMU measurements have been collected.
        if (calibration_state == 0) {
            calibration_count++;
            if (calibration_count == 2000) {
                calibration_state = 1;
                calibration_count = 0;
            }
        } else if (calibration_state == 1) {
            accelx_offset += accelx;
            accely_offset += accely;
            accelz_offset += accelz;
            gyrox_offset += gyrox;
            gyroy_offset += gyroy;
            gyroz_offset += gyroz;
            calibration_count++;
            if (calibration_count == 2000) {
                calibration_state = 2;
                accelx_offset /= 2000.0;
                accely_offset /= 2000.0;
                accelz_offset /= 2000.0;
                gyrox_offset /= 2000.0;
                gyroy_offset /= 2000.0;
                gyroz_offset /= 2000.0;
                calibration_count = 0;
                doneCal = 1;
            }
        } else if (calibration_state == 2) {
            accelx -= (accelx_offset);
            accely -= (accely_offset);
            accelz -= (accelz_offset - accelzBalancePoint);
            gyrox -= gyrox_offset;
            gyroy -= gyroy_offset;
            gyroz -= gyroz_offset;

            yawrate = (gyroz * PI) / 180.0;
            yaw = yaw_1 + 0.0005 * yawrate + 0.0005 * yawrate_1;
            yaw_1 = yaw;
            yawrate_1 = yawrate;
            /*--------------Kalman Filtering code
             * start---------------------------------------------------------------------*/
            float tiltrate = (gyrox * PI) / 180.0; // rad/s
            float pred_tilt, z, kalman_y, S;
            // Prediction Step
            pred_tilt = kalman_tilt + T * tiltrate;
            pred_P = kalman_P + Q;
            // Update Step
            z = -accelz; // Note the negative here due to the polarity of AccelZ
            kalman_y = z - pred_tilt;
            S = pred_P + R;
            kalman_K = pred_P / S;
            kalman_tilt = pred_tilt + kalman_K * kalman_y;
            kalman_P = (1 - kalman_K) * pred_P;

            numSPIBcalls++;
            // Kalman Filter used
            tilt_array[numSPIBcalls] = kalman_tilt;
            gyro_array[numSPIBcalls] = tiltrate;
            LeftWheelArray[numSPIBcalls] = readEncLeft();
            RightWheelArray[numSPIBcalls] = readEncRight();

            if (numSPIBcalls >= 3) { // should never be greater than 3
                tilt_value = (tilt_array[0] + tilt_array[1] + tilt_array[2] + tilt_array[3]) / 4.0;
                gyro_value = (gyro_array[0] + gyro_array[1] + gyro_array[2] + gyro_array[3]) / 4.0;
                LeftWheel = (LeftWheelArray[0] + LeftWheelArray[1] + LeftWheelArray[2] + LeftWheelArray[3]) / 4.0;
                RightWheel = (RightWheelArray[0] + RightWheelArray[1] + RightWheelArray[2] + RightWheelArray[3]) / 4.0;
                numSPIBcalls = -1;

                PieCtrlRegs.PIEIFR12.bit.INTx9 = 1; // Manually cause the interrupt for the SWI
            }
        }

        LEDBlinkCount++;

        if ((LEDBlinkCount % 200) == 0) {
            if (doneCal == 0) {
                GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1; // Blink Blue LED while calibrating
            }
            GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1; // Always Block Red LED
            if (UARTPrint == 0) {
                UARTPrint = 1; // Tell While loop to print
            }            
        }
    } else if (CurrentChip == DAN28027) {
        DAN28027Garbage = SpibRegs.SPIRXBUF;
        dan28027adc1 = SpibRegs.SPIRXBUF;
        dan28027adc2 = SpibRegs.SPIRXBUF;
        CurrentChip = MPU9250;
        SpibRegs.SPIFFCT.bit.TXDLY = 0;
    }
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

//adcd1 pie interrupt
__interrupt void ADCD_ISR (void) {
   adcd0result = AdcdResultRegs.ADCRESULT0;
   adcd1result = AdcdResultRegs.ADCRESULT1;

   // Here covert ADCIND0 to volts
   adcd0volts = adcd0result*(3.0/4096.0);
   adcd1volts = adcd1result*(3.0/4096.0);

   // Here write voltages value to DACA
   setDACA(adcd0volts);

   numADCDcalls++;
   AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
   PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void setupSpib(void) // Call this function in main() somewhere after the DINT; line of code.
{
    int16_t temp = 0;
    
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0);               // Set as GPIO9 and used as DAN28027 SS
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO9 an Output Pin
    GpioDataRegs.GPASET.bit.GPIO9 = 1;                   // Initially Set GPIO9/SS High so DAN28027 is not selected

    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0);               // Set as GPIO66 and used as MPU-9250 SS
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO66 an Output Pin
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;                   // Initially Set GPIO66/SS High so MPU-9250 is not selected

    GPIO_SetupPinMux(63, GPIO_MUX_CPU1, 15); // Set GPIO63 pin to SPISIMOB
    GPIO_SetupPinMux(64, GPIO_MUX_CPU1, 15); // Set GPIO64 pin to SPISOMIB
    GPIO_SetupPinMux(65, GPIO_MUX_CPU1, 15); // Set GPIO65 pin to SPICLKB

    EALLOW;
    GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0; // Enable Pull-ups on SPI PINs Recommended by TI for SPI Pins
    GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;
    GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;
    GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    EDIS;

    SpibRegs.SPICCR.bit.SPISWRESET = 0; // Put SPI in Reset
    SpibRegs.SPICTL.bit.CLK_PHASE = 1;    // This happens to be the mode for both the DAN28027 and
    SpibRegs.SPICCR.bit.CLKPOLARITY = 0;  // The MPU-9250, Mode 01.
    SpibRegs.SPICTL.bit.MASTER_SLAVE = 1; // Set to SPI Master
    SpibRegs.SPICCR.bit.SPICHAR = 0xF;    // Set to transmit and receive 16-bits each write to SPITXBUF
    SpibRegs.SPICTL.bit.TALK = 1;         // Enable transmission
    SpibRegs.SPIPRI.bit.FREE = 1;         // Free run, continue SPI operation
    SpibRegs.SPICTL.bit.SPIINTENA = 0;    // Disables the SPI interrupt

    SpibRegs.SPIBRR.bit.SPI_BIT_RATE = 49; // Set SCLK bit rate to 1 MHz so 1us period. SPI base clock is
    // 50MHZ. And this setting divides that base clock to create SCLK's period
    SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason
    SpibRegs.SPIFFTX.bit.SPIRST = 1;     // Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    SpibRegs.SPIFFTX.bit.SPIFFENA = 1;   // Enable SPI FIFO enhancements
    SpibRegs.SPIFFTX.bit.TXFIFO = 0;     // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1;  // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1;  // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFIENA = 1;    // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL
    SpibRegs.SPIFFCT.bit.TXDLY = 0;
    SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset
    SpibRegs.SPIFFTX.bit.TXFIFO = 1;      // Release transmit FIFO from reset.
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    SpibRegs.SPICTL.bit.SPIINTENA = 1;    // Enables SPI interrupt. !! I don't think this is needed. Need to Test
    SpibRegs.SPIFFRX.bit.RXFFIL = 16; // Interrupt Level to 16 words or more received into FIFO causes interrupt. This
                                      // is just the initial setting for the register. Will be changed below

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    SpibRegs.SPITXBUF = (0x1300 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0013);
    SpibRegs.SPITXBUF = (0x0200 | 0x0000);
    SpibRegs.SPITXBUF = (0x0800 | 0x0006);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while (SpibRegs.SPIFFRX.bit.RXFFST != 7)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    SpibRegs.SPITXBUF = (0x2300 | 0x0000);
    SpibRegs.SPITXBUF = (0x4000 | 0x008C);
    // for compass
    SpibRegs.SPITXBUF = (0x0100 | 0x00D8);
    SpibRegs.SPITXBUF = (0x0C00 | 0x000A);
    while (SpibRegs.SPIFFRX.bit.RXFFST != 4)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x2A00 | 0x0081);
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3800 | 0x0001); // 0x3800
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3A00 | 0x0001); // 0x3A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6400 | 0x0001); // 0x6400
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6700 | 0x0003); // 0x6700
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6A00 | 0x0020); // 0x6A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6B00 | 0x0001); // 0x6B00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7500 | 0x0071); // 0x7500
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7700 | 0x00EB); // 0x7700
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7800 | 0x0012); // 0x7800
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7A00 | 0x0010); // 0x7A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7B00 | 0x00FA); // 0x7B00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7D00 | 0x0021); // 0x7D00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x0050); // 0x7E00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);
    
    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

// SWI_isr,  Using this interrupt as a Software started interrupt
__interrupt void SWI_isr(void) {

    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
    // making it lower priority than all other Hardware interrupts.
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm("       NOP"); // Wait one cycle
    EINT;              // Clear INTM to enable interrupts

    //LLA: combined SWI. Order (Dan's): wheel speeds, sensors, pose, then the states, then the wheel PI
    //wheel speeds (m/s) from the averaged encoder angles
    VLeftK = (LeftWheel - LeftWheel_1) / 0.004;
    VRightK = (RightWheel - RightWheel_1) / 0.004;
    VLeftK = VLeftK * Rwh;   // meters per second
    VRightK = VRightK * Rwh; // meters per second

    //distance sensors (mm). Bad reading = max distance
    //LLA: both read sensor_bias_mm too long, so take it off. The right sensor points right_sensor_angle = 45 degrees
    //LLA: off straight ahead, so the wall's sideways distance is the reading x sin(angle)
    if (measure_status_1 == 0) {
        distright = (dis_1 - sensor_bias_mm)*sin(right_sensor_angle); //sideways distance from the right sensor to the wall
    } else {
        distright = 1400;
    }
    if (measure_status_3 == 0) {
        distfront = dis_3 - sensor_bias_mm;
    } else {
        distfront = 1400;
    }

    //LLA: first tick: start pose, robot center at (x_start, y_start) facing +x
    if (numSWIcalls == 0) {
        x = x_start;
        y = y_start;
        bearing_offset = -yaw; //so bearing = 0 at the start pose
    }
    //LLA: Vref/turn start every tick at what Python sent (0 if nothing), so the GUI can still drive the robot.
    //LLA: A state or motion function below overwrites them when it runs
    Vref = fromPYvalues[0];
    turn = fromPYvalues[1];

    //pose: gyro heading plus the wall re-zero correction, then x, y by the trapezoid rule
    bearing = yaw + bearing_offset;
    xdot = 0.5 * (VLeftK + VRightK) * cos(bearing);
    ydot = 0.5 * (VLeftK + VRightK) * sin(bearing);
    x = x + (xdot + xdot_1) * 0.002;
    y = y + (ydot + ydot_1) * 0.002;

    //LLA: read the camera first, so the states below can use ball_seen and hole_seen
    readCamera();
    //GLC: States are updated within respective functions
    switch (curr_state) {
        case SWEEP:
            runRobotSweep();
            break;
        case HOME:
            runRobotHome();
            break;
        case POSITION:
            runRobotPosition();
            break;
        case STOPPED:
            break;
    }

    //wheel PI with steering (Dan's)
    e_turn = turn + (VLeftK - VRightK);

    eLeft_K = Vref - VLeftK - KPturn * e_turn;
    ILeft_K = ILeft_K1 + 0.004 * (eLeft_K + eLeft_K1) / 2;
    uLeft = K_p * eLeft_K + K_i * ILeft_K;

    eRight_K = Vref - VRightK + KPturn * e_turn;
    IRight_K = IRight_K1 + 0.004 * (eRight_K + eRight_K1) / 2;
    uRight = K_p * eRight_K + K_i * IRight_K;
    if (fabs(uRight) > 10) {
        IRight_K = IRight_K1;
    }
    if (fabs(uLeft) > 10) {
        ILeft_K = ILeft_K1;
    }

    setEPWM2A(uRight);
    setEPWM2B(uLeft);
    setF28027EPWM1A(uRight); // for 28027 PWM output Ask TA why you would use this
    setF28027EPWM1B(uLeft);

    //LLA: new packet from Python. Slots 1-2 are Vref/turn (read above, before the states). Slots 3-8 are tuning
    //LLA: values from the GUI; 0 or less = keep the current value, so a GUI box left at 0 can't zero a gain
    if (NewPYData == 1) {
        NewPYData = 0;
        printPY1 = fromPYvalues[0];
        printPY2 = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
        if (printPY3 > 0.0) drive_speed = printPY3;  //cruise speed (m/s)
        if (printPY4 > 0.0) Kh = printPY4;           //heading gain
        if (printPY5 > 0.0) turn_max = printPY5;     //largest turn the motion functions command
        if (printPY6 > 0.0) KPturn = printPY6;       //turn gain (wheel PI steering)
        if (printPY7 > 0.0) goal_tol = printPY7;     //goToPoint arrive distance (m)
        if (printPY8 > 0.0) wall_stop_mm = printPY8; //stop this far from the front wall (mm)
    }

    //send pose, ball, hole and status to Python every 13*4ms = 52ms
    if ((numSWIcalls % 13) == 0) {
        DataToPython.floatData[0] = x;
        DataToPython.floatData[1] = y;
        DataToPython.floatData[2] = bearing;
        DataToPython.floatData[3] = ball_x; //0,0 = not found yet
        DataToPython.floatData[4] = ball_y;
        DataToPython.floatData[5] = hole_x;
        DataToPython.floatData[6] = hole_y;
        DataToPython.floatData[7] = 10.0 * curr_state + sweep_phase; //status
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i = 0; i < PYNUM_TOFROM_FLOATS * 4; i++) {
            if (i % 2 == 0) {
                PYsenddata[i + 2] = DataToPython.rawData[i / 2] & 0xFF;
            } else {
                PYsenddata[i + 2] = (DataToPython.rawData[i / 2] >> 8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4 * PYNUM_TOFROM_FLOATS + 2);
    }

    // save past states for next 4ms call of SWI
    xdot_1 = xdot;
    ydot_1 = ydot;
    IRight_K1 = IRight_K;
    eRight_K1 = eRight_K;
    ILeft_K1 = ILeft_K;
    eLeft_K1 = eLeft_K;
    LeftWheel_1 = LeftWheel;
    RightWheel_1 = RightWheel;

    SpibRegs.SPIFFCT.bit.TXDLY = 16;  // Ask TA if you should use DAN28027 PWM
    CurrentChip = DAN28027;
    SpibRegs.SPIFFRX.bit.RXFFIL = 3;
    GpioDataRegs.GPACLEAR.bit.GPIO9 = 1;
    SpibRegs.SPITXBUF = 0x00DA;
    SpibRegs.SPITXBUF = EPwm1A_F28027;
    SpibRegs.SPITXBUF = EPwm1B_F28027;

    numSWIcalls++;

    DINT; // No code after this statement
}

//LLA: ===== MiniGolf code: state functions (Grace, Simi), then motion/camera functions (Lucas) =====
//GLC: Variables for finding ball and hole via sweeping path
float hole_x = 0;
float hole_y = 0;

float ball_x = 0;
float ball_y = 0;

// // bool ballFound = FALSE; 
// // bool holeFound = FALSE;

// //int numSensed = 0; 
// //bool toBeFound = false;
// float wallThreshold = 400; //TUNE

// bool turnLeft = TRUE; 
// int16_t state = 0; //drive vs turn state (for sweep)

// int16_t laneNum = 0;   //count how many lanes have occurred 
// int16_t maxLanes = 6; //EDIT

/* G: (Reference)
    typedef enum {
        SWEEP = 10,
        HOME = 20, 
        POSITION = 30,  
        STOPPED = 4,
    } RobotState;
*/

int16_t sweep_mode = 0; 
int16_t hole_located = 0; 
int16_t ball_located = 0; 
//G: lawnmower sweep ------------------------------
//G: this updates the Robot's state based on Sweep's State
//G: using ball_seen & hole_seen, which are updated via readCamera before Sweep State
void runRobotSweep(void) {
    int16_t temp; //what sweepStep / centerBlob returned this tick
    //G: If robot sweeps whole pen but finds nothing
    if (lane >= maxLane) {
        sweep_mode = 5;
        curr_state = STOPPED;
    }
    //Debug option: can manually fix state to debug each state (sweep_mode  =2;)
    switch (sweep_mode) {
    case 0://initialization of sweep, nothing seen yet
        sweepReset();
        stopRobot();
        ball_located = 0; //fresh sweep: nothing located yet
        hole_located = 0;
        sweep_mode = 1;
        break;
    case 1:
        //ball seen but not located
        if (ball_seen == 1 && ball_located == 0) {
            stopRobot();
            sweep_mode = 2;
            break; //stopped this tick, don't let sweepStep drive again
        }

        //hole seen but not located
        if (hole_seen == 1 && hole_located == 0) {
            stopRobot();
            sweep_mode = 3;
            break;
        }

        temp = sweepStep();
        if (temp == MOTION_DONE) {
            sweep_mode = 4;
        } else if (temp == MOTION_BLOCKED) {
            stopRobot();
            curr_state = STOPPED;
        }
        break;
    case 2: //ball seen but not located
        temp = centerBlob(ball_col, ball_seen);
        if (temp == MOTION_DONE) {
            locateBall(); 
            ball_located = 1;
            if (hole_located == 1) {
                sweep_mode = 4; //aka done
            } else {
                sweep_mode = 1; //keep sweeping
            }
        }
        break; 
    case 3: //same as 2 but for hole now
        temp = centerBlob(hole_col, hole_seen);
        if (temp == MOTION_DONE) {
            locateHole();
            hole_located = 1;
            if (ball_located == 1) {
                sweep_mode = 4; //aka done
            } else {
                sweep_mode = 1; //keep sweeping
            }
        }
        break;
    case 4: //both are found!! 
        stopRobot();
        sweep_mode = 0; //not sure if we need this?
        curr_state = HOME; 
        break; 
    case 5: //failed to find anything state
        stopRobot();
    }

    //Case 1: Both ball and hole are found, change RobotState
    // if (((ball_seen == 1) && (hole_seen== 1))) {
    //     curr_state = HOME; 
    // }
    // //Case 2: 
    // if (centerBlob(col, ball_seen) == MOTION_DONE) {
    //     locateBall(); 
    // }
    
    // if (((ball_seen == 1) && (hole_seen== 1)) || sweepState == MOTION_DONE) {
    //     curr_state = HOME; 
    // }

    // if (ball_seen == 1) {
    //     locateBall(); 
    //     centerBlob(col, ball_seen); 
    // }
    // if (hole_seen == 1) {
    //     centerBlob(col, hole_seen); 
    // }
   
    // int16_t sweepState = sweepStep();
    // //G: Case 1: Both ball and hole are found, or robot swept whole pen and did not find it
    // if (((ball_seen == 1) && (hole_seen== 1)) || sweepState == MOTION_DONE) {
    //     curr_state = HOME; 
    // } else if (sweepState == MOTION_RUNNING) {


    //     return; 
    // } else if  (sweepState == MOTION_BLOCKED) { //G: TO FIX THIS, add obstacle avoidance 
    //     curr_state = STOPPED; 
    // }
}

void runRobotHome(void) {



    //avoid ball here 
    //Get to home position (0,0) 
    //optional: IF drift is terrible, run recalibration in bottom right corner (would have to clear any offsets obtained)
                        // set (x = width/2, y = 0 )
                        //backtrack to (0,0) position 
    curr_state = 30; //change state to Position; 
}

//G: posiiton to hit ball ------------------------------
void runRobotPosition(void) {
    //do math to calculate the line between hole and ball, calculate position behind the ball  
    float holetoball_dist = setupPoint(); 

    //go to that position
    goToPoint(setup_x, setup_y, 0.25); 

    //pi controller to achieve angle of ball in the center of the robot's camera
    turnTo(setup_h);

    //push, depending on distance, max speed is 2
    //float push_speed = holetoball_dist*(/2.0);
    driveHeading(setup_h, 0.75);

    //update state
    curr_state = 4; //stopped
}

//BEGIN motion functions ================ path planning / motion (Lucas) ================
//All non-blocking: a state calls ONE of these per SWI tick (4 ms). Each sets Vref/turn for this tick
//and returns MOTION_RUNNING until finished, then MOTION_DONE (or MOTION_BLOCKED). Odometry is one tick old.
int16_t settle_count = 0;    //ticks inside the turn tolerance
int16_t wall_wait = 0;      //ticks waited at a wall
int16_t uturn_phase = 0;  //U-turn: 0 pivot 90, 1 shift a lane, 2 pivot 90
float uturn_x = 0.0;      //where the lane shift started
float uturn_y = 0.0;
float uturn_len = 0.0;    //how far this shift goes (m)
float lane_y = 0.0;    //sweep: y of the current lane line (m)
float Kct = 2.0;       //sweep: how hard it steers back onto the lane line when off it sideways
int16_t rw_on = 0;    //right-wall re-zero: wall seen last tick
float rw_d = 0.0;      //filtered distright (mm)
float rw_s_start = 0.0;   //start of the bearing-fit window: distance along the lane there (m)
float rw_d_start = 0.0;   //start of the bearing-fit window: wall distance there (mm)
float rw_s_prev = 0.0;    //distance along the lane last tick (m)
float rw_err_sum = 0.0;   //sum of (odometry bearing error x distance driven) over the window
float rw_dist_sum = 0.0;  //distance driven over the window (m); rw_err_sum/rw_dist_sum = average bearing error
float rw_gate = 0.15;     //right sensor reading must be within this of where odometry says the side wall is (m), else skipped

//keep a number inside a range (e.g. cap the turn command)
//Inputs: v, lo, hi
//Outputs: returns v limited to lo..hi
float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

//keep an angle between -pi and pi so turns go the short way (e.g. -20 deg, not 340 deg)
//Inputs: angle a (rad)
//Outputs: returns the same angle in -pi..pi
float wrapAngle(float a) {
    while (a > PI) a -= TWOPI;
    while (a < -PI) a += TWOPI;
    return a;
}

//LLA: fix x or y from a wall reading. The walls are at known spots (x = 0 or ARENA_X, y = 0 or ARENA_Y), so a wall
//LLA: d m away in direction a gives x or y exactly. Skipped if that is more than 0.5 m from odometry (the sensor
//LLA: saw the ball or misread)
//Inputs: a = direction the sensor faces (rad), d = wall to robot center (m)
//Outputs: x or y
void fixFromWall(float a, float d) {
    float meas;       //x or y worked out from the wall
    int16_t is_x = 1; //1 = this wall fixes x, 0 = it fixes y
    if (cos(a) > 0.7) { //facing +x: far x wall
        meas = ARENA_X - d;
    } else if (cos(a) < -0.7) { //facing -x: x = 0 wall
        meas = d;
    } else if (sin(a) > 0.7) { //facing +y: far y wall
        meas = ARENA_Y - d;
        is_x = 0;
    } else { //facing -y: y = 0 wall
        meas = d;
        is_x = 0;
    }
    if (is_x == 1 && fabs(meas - x) < 0.5) x = meas;
    if (is_x == 0 && fabs(meas - y) < 0.5) y = meas;
}

//stop the robot for this tick (motion functions call it when they finish or get blocked)
//Inputs: none
//Outputs: Vref = turn = 0
void stopRobot(void) {
    Vref = 0.0;
    turn = 0.0;
}

//LLA: every tick: if the camera sent a new ball or hole packet, save its largest blob ([0] area, [1] column, [2] row)
//LLA: and count packets in a row with and without it. No packet for cam_timeout ticks = not seen.
//LLA: While a color is missing, col/row keep the last place it was seen
//Inputs: none (uses NewCAMDataThreshold1/2 and fromCAMvaluesThreshold1/2 from the SerialB interrupt)
//Outputs: ball_area/col/row/count/miss/seen/age and the same for hole; clears NewCAMDataThreshold1/2
void readCamera(void) {
    //ball (Threshold1, ** header)
    if (NewCAMDataThreshold1 == 1) { //new ball packet
        NewCAMDataThreshold1 = 0;
        ball_age = 0;
        ball_area = fromCAMvaluesThreshold1[0];
        if (ball_area > 0.0) { //ball in this packet
            ball_col = fromCAMvaluesThreshold1[1];
            ball_row = fromCAMvaluesThreshold1[2];
            if (ball_count < 1000) ball_count++; //capped so it can't overflow
            ball_miss = 0;
            if (ball_count >= cam_frames) ball_seen = 1;
        } else { //not in this packet
            ball_count = 0;
            if (ball_miss < 1000) ball_miss++;
            if (ball_miss >= cam_frames) ball_seen = 0;
        }
    } else if (ball_age < cam_timeout) { //no packet this tick, count how long
        ball_age++;
    } else { //no packet for cam_timeout ticks: don't trust old data
        ball_area = 0.0;
        ball_count = 0;
        ball_seen = 0;
    }

    //hole (Threshold2, *! header), same steps as the ball
    if (NewCAMDataThreshold2 == 1) {
        NewCAMDataThreshold2 = 0;
        hole_age = 0;
        hole_area = fromCAMvaluesThreshold2[0];
        if (hole_area > 0.0) {
            hole_col = fromCAMvaluesThreshold2[1];
            hole_row = fromCAMvaluesThreshold2[2];
            if (hole_count < 1000) hole_count++;
            hole_miss = 0;
            if (hole_count >= cam_frames) hole_seen = 1;
        } else {
            hole_count = 0;
            if (hole_miss < 1000) hole_miss++;
            if (hole_miss >= cam_frames) hole_seen = 0;
        }
    } else if (hole_age < cam_timeout) {
        hole_age++;
    } else {
        hole_area = 0.0;
        hole_count = 0;
        hole_seen = 0;
    }
}

//drive forward while steering to hold a heading (P control on the bearing error)
//Inputs: heading (rad), speed (m/s)
//Outputs: Vref, turn
void driveHeading(float heading, float speed) {
    float e = wrapAngle(heading - bearing); //heading error (rad)
    if (fabs(e) > 0.5) Vref = 0.0; //more than ~30 deg off: pivot in place first
    else Vref = speed;
    turn = clampf(Kh*e, -turn_max, turn_max);
}

//pivot in place to a heading
//Inputs: heading (rad)
//Outputs: Vref, turn; returns RUNNING, DONE after 100 ms within 3 deg
int16_t turnTo(float heading) {
    driveHeading(heading, 0.0);
    if (fabs(wrapAngle(heading - bearing)) < 0.05) settle_count++; //within 0.05 rad (~3 deg)
    else settle_count = 0;
    if (settle_count >= 25) { //25 ticks x 4 ms = 100 ms
        settle_count = 0;
        stopRobot();
        return MOTION_DONE;
    }
    return MOTION_RUNNING;
}

//drive a heading until the front wall is stop_mm away, slowing over the last 300 mm
//Inputs: heading (rad), speed (m/s), stop_mm (mm)
//Outputs: Vref, turn; returns RUNNING, DONE at the wall
int16_t driveToWall(float heading, float speed, float stop_mm) {
    float v = speed;
    if (distfront > 1.0 && distfront < 1400.0) { //valid reading (0 = no CAN read yet, 1400 = error)
        if (distfront < stop_mm) {
            stopRobot();
            return MOTION_DONE;
        }
        v = speed*clampf((distfront - stop_mm)/300.0, 0.3, 1.0); //never below 30% speed
    }
    driveHeading(heading, v);
    return MOTION_RUNNING;
}

//how far the arena wall is in direction a, from the robot's x, y (odometry, not the sensors)
//Inputs: direction a (rad)
//Outputs: returns the distance to that wall (m)
float distToWallAhead(float a) {
    if (cos(a) > 0.7) return ARENA_X - x; //facing +x: far x wall
    if (cos(a) < -0.7) return x;          //facing -x: x = 0 wall
    if (sin(a) > 0.7) return ARENA_Y - y; //facing +y: far y wall
    return y;                             //facing -y: y = 0 wall
}

//LLA: end-of-lane U-turn in 3 steps (uturn_phase): 0 pivot 90 deg toward the next lane (left on even lanes,
//LLA: right on odd), 1 drive forward one lane width, 2 pivot 90 deg more to face back down the new lane
//Inputs: lane_heading = direction of the lane just finished (rad), lane_w = lane spacing (m); uses lane, x, y, distfront
//Outputs: Vref, turn; returns RUNNING, DONE when facing down the new lane, BLOCKED if less than half a lane of room is left
int16_t uTurn(float lane_heading, float lane_w) {
    float h; //heading during the shift: toward the next lane
    float dx, dy;
    int16_t left; //1 = next lane is to the left
    if ((lane % 2) == 0) { //even lanes face +x, next lane is +y = left: turn CCW
        left = 1;
        h = lane_heading + HALFPI;
    } else { //odd lanes face -x, next lane is +y = right: turn CW
        left = 0;
        h = lane_heading - HALFPI;
    }
    switch (uturn_phase) {
    case 0: //pivot to face the next lane, then work out how far to shift
        if (turnTo(h) == MOTION_DONE) {
            uturn_x = x;
            uturn_y = y;
            rw_on = 0;
            uturn_len = clampf(distToWallAhead(h) - 0.25, 0.0, lane_w); //one lane, staying 0.25 m off the side wall
            if (uturn_len < 0.5*lane_w) return MOTION_BLOCKED; //less than half a lane left: arena covered
            uturn_phase = 1;
        }
        break;
    case 1: //drive forward one lane at half speed. Only left U-turns have the end wall on the right sensor
        if (left) rezeroRightWall(h, clampf(0.8*uturn_len, 0.1, 0.25)); //short last shift -> shorter fit
        dx = x - uturn_x;
        dy = y - uturn_y;
        //stop after uturn_len, or if the front wall is closer than wall_stop_mm (backup in case odometry is off)
        if (dx*dx + dy*dy >= uturn_len*uturn_len || (distfront > 1.0 && distfront < wall_stop_mm)) {
            stopRobot();
            uturn_phase = 2;
        } else {
            driveHeading(h, 0.5*drive_speed);
        }
        break;
    default: //2: pivot to face back down the new lane. turnTo takes the short way, so it keeps turning the same way
        if (turnTo(lane_heading + PI) == MOTION_DONE) {
            uturn_phase = 0;
            return MOTION_DONE;
        }
        break;
    }
    return MOTION_RUNNING;
}

//LLA: drive to (xg, yg): pivot toward it, drive and steer, slow down near it. Inside goal_near it stops steering and
//LLA: drives straight in, in reverse if it went past (from Dan's xy_control), so it can't circle the goal. Does not avoid the ball
//Inputs: goal xg, yg (m), top speed (m/s); uses x, y, bearing, distfront
//Outputs: Vref, turn; returns RUNNING, DONE within goal_tol of the goal, BLOCKED if the front wall is within 100 mm
int16_t goToPoint(float xg, float yg, float speed) {
    float dx = xg - x;
    float dy = yg - y;
    float d = sqrt(dx*dx + dy*dy);              //distance to the goal (m)
    float v = clampf(0.8*d + 0.05, 0.0, speed); //slow down near the goal
    if (d < goal_tol) {
        stopRobot();
        return MOTION_DONE;
    }
    if (distfront > 1.0 && distfront < 100.0) {
        stopRobot();
        return MOTION_BLOCKED;
    }
    if (d < goal_near) { //close: no steering, straight in
        turn = 0.0;
        if (fabs(wrapAngle(atan2(dy, dx) - bearing)) > HALFPI) Vref = -v; //goal is behind the robot (went past it): back up
        else Vref = v;
        return MOTION_RUNNING;
    }
    driveHeading(atan2(dy, dx), v);
    return MOTION_RUNNING;
}

//setup point: where the robot should stand to push the ball into the hole. It is on the straight line
//from the hole through the ball, 'back' m past the ball. Math only, does not move the robot
//Inputs: none (uses ball_x, ball_y, hole_x, hole_y; back is set inside)
//Outputs: setup_x, setup_y (spot), setup_h (heading); returns the hole to ball distance (m)
float setupPoint() {
    float back = 0.2286;           //9 in -> m
    float dx = ball_x - hole_x;    //step from the hole to the ball
    float dy = ball_y - hole_y;
    float d = sqrt(dx*dx + dy*dy); //hole to ball distance
    if (d < 0.01) d = 0.01;        //ball on the hole: avoid dividing by 0
    setup_x = ball_x + back*dx/d; //from the ball, 'back' m further in the hole -> ball direction
    setup_y = ball_y + back*dy/d;
    setup_h = atan2(-dy, -dx);    //heading from the ball toward the hole
    return d;
}

//front-wall re-zero: robot is stopped facing a wall. The wall is at a known spot, so the front sensor
//distance fixes x (facing an x wall) or y (facing a y wall)
//Inputs: heading (rad); uses distfront
//Outputs: x or y
void rezeroFrontWall(float heading) {
    float d;
    if (distfront < 1.0 || distfront >= 1400.0) return; //no valid reading
    d = distfront*0.001 + front_sensor_offset; //wall to robot center (m)
    fixFromWall(heading, d);
}

//right-wall re-zero: while driving straight along a wall on the robot's right, use the right sensor to
//fix odometry drift. Two fixes:
//1. position: the wall is at a known spot, so (wall distance) tells us x or y exactly, every tick.
//2. heading: if the wall distance grows or shrinks as we drive, we're not parallel to it. Every 'win' m,
//   compare that real angle to the angle odometry thinks it is, and correct bearing by the difference.
//Inputs: heading = direction being driven (rad), win = distance driven between heading fixes (m); uses distright, x, y, bearing
//Outputs: x or y, bearing_offset
void rezeroRightWall(float heading, float win) {
    float r = heading - HALFPI;                //direction of the wall on the right (90 deg right of heading)
    float s = x*cos(heading) + y*sin(heading); //how far along the lane we are (m)
    float d, corr;
    float wall_expect = distToWallAhead(r) - right_sensor_offset; //how far odometry says the side wall is from the sensor (m)
    //skip (and restart) if: no wall in range (0-500 mm), robot is turning (> ~6 deg off heading),
    //or the reading jumped > 50 mm (ball, gap, corner)
    if (distright < 1.0 || distright > 500.0 || fabs(wrapAngle(heading - bearing)) > 0.1
        || (rw_on && fabs(distright - rw_d) > 50.0)) {
        rw_on = 0;
        return;
    }
    //the right sensor is angled 45 deg forward, so near the end of a lane it sees the end wall ahead,
    //not the side wall. Skip readings more than rw_gate from where odometry says the side wall is
    if (fabs(distright*0.001 - wall_expect) > rw_gate) {
        rw_on = 0;
        return;
    }
    if (rw_on == 0) { //first good tick: start tracking from here
        rw_on = 1;
        rw_d = distright;
        rw_d_start = distright;
        rw_s_start = s;
        rw_s_prev = s;
        rw_err_sum = 0.0;
        rw_dist_sum = 0.0;
        return;
    }
    rw_d += 0.1*(distright - rw_d); //smooth the reading (low-pass, ~40 ms)
    rw_err_sum += wrapAngle(bearing - heading)*fabs(s - rw_s_prev); //odometry's heading error x distance driven
    rw_dist_sum += fabs(s - rw_s_prev);
    rw_s_prev = s;
    //fix 1, position
    d = rw_d*0.001 + right_sensor_offset; //mm -> m, wall to robot center
    fixFromWall(r, d);
    //fix 2, heading: once we've driven 'win' m
    if (fabs(s - rw_s_start) >= win && rw_dist_sum > 0.8*win) {
        //real angle to the wall = atan(change in wall distance / distance driven), minus
        //odometry's average angle over the same stretch = how wrong bearing is
        corr = atan((rw_d - rw_d_start)*0.001/(s - rw_s_start)) - rw_err_sum/rw_dist_sum;
        if (fabs(corr) < 0.25) bearing_offset += corr; //only small fixes (< ~14 deg); bigger = bad read, skip
        rw_s_start = s; //start the next window
        rw_d_start = rw_d;
        rw_err_sum = 0.0;
        rw_dist_sum = 0.0;
    }
}

//lawnmower sweep of the arena, one step per tick. Lanes go back and forth along x, each one lane_width further +y.
//Stop calling it to look at the ball, call it again to resume; sweepReset() starts over.
//Inputs: none (uses lane, sweep_phase, lane_y, drive_speed, lane_width, wall_stop_mm)
//Outputs: Vref, turn, lane; returns RUNNING, DONE when no room is left for another lane
int16_t sweepStep(void) {
    float h;   //lane direction (rad)
    float hc;  //h plus a small correction to steer back onto the lane line
    int16_t r; //what uTurn returned
    if ((lane % 2) == 0) h = 0.0; //even lanes face +x
    else h = PI;                  //odd lanes face -x
    //sweep_phase remembers the step between ticks: 0 drive lane, 1 stop at wall, 2 U-turn, 3 done
    switch (sweep_phase) {
    case 0: //drive the lane to the far wall
        rezeroRightWall(h, 0.25); //fix position from the side wall if there is one
        hc = h - clampf(Kct*(y - lane_y)*cos(h), -0.3, 0.3);
        if (driveToWall(hc, drive_speed, wall_stop_mm) == MOTION_DONE) {
            wall_wait = 0;
            sweep_phase = 1;
        }
        break;
    case 1: //stopped at the wall: after 100 ms fix x from it
        stopRobot();
        wall_wait++;
        if (wall_wait >= 25) {
            rezeroFrontWall(h);
            rw_on = 0;
            sweep_phase = 2;
        }
        break;
    case 2: //U-turn into the next lane (uTurn picks left or right from lane)
        r = uTurn(h, lane_width);
        if (r == MOTION_DONE) {
            lane++;
            lane_y = y;
            sweep_phase = 0;
        } else if (r == MOTION_BLOCKED) { //no room for another lane
            sweep_phase = 3;
        }
        break;
    default: //3: arena covered
        stopRobot();
        return MOTION_DONE;
    }
    return MOTION_RUNNING;
}

//start the lawnmower sweep over from the first lane
//Inputs: none (uses y)
//Outputs: lane, sweep_phase, uturn_phase and the tick counters back to 0; lane_y = y
void sweepReset(void) {
    sweep_phase = 0;
    lane = 0;
    uturn_phase = 0;
    settle_count = 0;
    wall_wait = 0;
    rw_on = 0;
    lane_y = y; //lane 0 holds the start y (keeps it off the first wall)
}

//LLA: camera turn + locate. Use: when ball_seen is 1, call centerBlob(ball_col, ball_seen) every tick;
//LLA: on the tick it returns MOTION_DONE call locateBall(). Same for the hole with hole_col, hole_seen, locateHole()
int16_t center_count = 0; //ticks in a row the blob has been centered

//turn in place until the blob is in the center column (Lab 7 Ex 5).
//Blob not seen: stops and returns RUNNING, so only call it while seen is 1.
//Inputs: col = ball_col or hole_col, seen = ball_seen or hole_seen
//Outputs: Vref, turn; returns RUNNING, DONE after 100 ms centered
int16_t centerBlob(float col, int16_t seen) {
    float e = cam_center_col - col; //columns off center, + = blob is left of center
    stopRobot(); //no driving; turn stays 0 unless set below
    if (seen == 0) { //lost the blob: wait stopped
        center_count = 0;
        return MOTION_RUNNING;
    }
    //+ turn = turn left (same as turnTo), so a blob on the left (+e) turns left.
    //Not checked on the robot yet: if it turns away from the ball, the image is mirrored, so make Kcam negative
    if (fabs(e) > cam_deadband) { //off center: turn toward it
        turn = clampf(Kcam*e, -turn_max, turn_max);
        center_count = 0;
    } else {
        center_count++;
    }
    if (center_count >= 25) { //25 ticks x 4 ms = 100 ms
        center_count = 0;
        return MOTION_DONE;
    }
    return MOTION_RUNNING;
}

//camera row -> floor distance from the camera lens to the blob (Lab 7 Ex 4). Only right when the blob is
//centered (fisheye lens) and on the floor. Lower in the image (bigger row) = closer.
//Inputs: row = ball_row or hole_row
//Outputs: returns distance (m), never more than cam_dist_max
float rowToDist(float row) {
    float rows = row - cam_row0; //rows below the horizon
    if (rows < cam_k/cam_dist_max) return cam_dist_max; //at or above the horizon: too far to measure
    return cam_k/rows;
}

//ball position in the arena. Call once, right when centerBlob(ball_col, ball_seen) returns DONE:
//the ball is then straight ahead, so it is (camera distance + camera offset) along the bearing.
//Inputs: none (uses x, y, bearing, ball_row)
//Outputs: ball_x, ball_y (m)
void locateBall(void) {
    float d = rowToDist(ball_row) + cam_offset; //robot center to ball (m)
    ball_x = x + d*cos(bearing);
    ball_y = y + d*sin(bearing);
}

//hole position in the arena, same as locateBall. Call once, right when centerBlob(hole_col, hole_seen) returns DONE.
//Inputs: none (uses x, y, bearing, hole_row)
//Outputs: hole_x, hole_y (m)
void locateHole(void) {
    float d = rowToDist(hole_row) + cam_offset; //robot center to hole (m)
    hole_x = x + d*cos(bearing);
    hole_y = y + d*sin(bearing);
}

 //END motion functions =================================================================
