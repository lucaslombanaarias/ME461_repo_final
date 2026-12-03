//#############################################################################

//#############################################################################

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

#define PI          3.1415926535897932384626433832795
#define TWOPI       6.283185307179586476925286766559
#define HALFPI      1.5707963267948966192313216916398
// The Launchpad's CPU Frequency set to 200 you should not change this value
#define LAUNCHPAD_CPU_FREQUENCY 200

#include "F28379dCAN.h"

// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void);
void setupSpib(void);

extern uint32_t dis_1;
extern uint32_t dis_3;

extern uint32_t measure_status_1;
extern uint32_t measure_status_3;


// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
extern uint32_t numRXA;
uint16_t UARTPrint = 0;
uint16_t LEDdisplaynum = 0;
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

//Ex 1) raw joystick ADC values
int16_t adca0result;
int16_t adca1result;
int32_t adcacount;

int32_t SpibNumCalls = 0;
//Ex 1) joystick volts (xk) and filtered volts (yk)
float xk0 = 0;
float xk1 = 0;
float xk0_array[22] = {0};
float xk1_array[22] = {0};
float yk0 = 0;
float yk1 = 0;
float b[22] = {-4.3821884069440866e-04,
	6.0807670026235064e-04,
	3.1406253912868204e-03,
	8.7768009786225315e-03,
	1.8745713870486094e-02,
	3.3384353372803752e-02,
	5.1837442737665093e-02,
	7.2071154861486783e-02,
	9.1222809663499521e-02,
	1.0620981157506326e-01,
	1.1444142968951818e-01,
	1.1444142968951818e-01,
	1.0620981157506326e-01,
	9.1222809663499521e-02,
	7.2071154861486783e-02,
	5.1837442737665093e-02,
	3.3384353372803752e-02,
	1.8745713870486094e-02,
	8.7768009786225315e-03,
	3.1406253912868204e-03,
	6.0807670026235064e-04,
	-4.3821884069440866e-04};

//---------------------------------------------
//Ex 2) wheel angles (rad)
float LeftWheel = 0;
float RightWheel = 0;

//Ex 2) rad per meter. Pushed the robot 0.5 m and read 5.70 rad
float LW_RadperMeter = 5.70*2;
float RW_RadperMeter = 5.70*2;
//Ex 2) wheel distance (m)
float LW_dist = 0;
float RW_dist = 0;

//motor commands, -10 to 10. Ex 3 set these to 5, Ex 4 PI sets them now
float uLeft = 0.0;
float uRight = 0.0;

//Ex 3) position now (K), 4 ms ago (K_1), and speed (m/s)
float PosLeft_K = 0;
float PosLeft_K_1 = 0;
float VLeftK = 0;

float PosRight_K = 0;
float PosRight_K_1 = 0;
float VRightK = 0;

//Ex 4) PI speed control
float Vref = 0.0;  //target speed (m/s)
float Kp = 3.0; //speed P gain: raise if wheels are slow to reach Vref, lower if speed oscillates
float Ki = 25.0; //speed I gain: removes leftover speed error; lower if speed overshoots. Also tried 5 and 15. 25 reaches Vref fastest
float eLeftK = 0.0; //left error now
float eLeftK_1 = 0.0; //left error 4 ms ago
float ILeftK = 0.0; //left integral now
float ILeftK_1 = 0.0; //left integral 4 ms ago
float eRightK = 0.0; //same for the right wheel
float eRightK_1 = 0.0;
float IRightK = 0.0;
float IRightK_1 = 0.0;

//Ex 5) steering
float turn = 0.0; //turn setpoint, + turns left
float KPturn = 3.0; //turn gain: how hard the wheels correct to make the commanded turn; raise if turns lag, lower if it wobbles
float eTurn = 0.0; //turn error

//Ex 6) values from Python (3 to 8 not used) and the pose sent back
float printPY3 = 0;
float printPY4 = 0;
float printPY5 = 0;
float printPY6 = 0;
float printPY7 = 0;
float printPY8 = 0;
float x = 0; //robot's centerpoint
float y = 0;
float bearing = 0;
extern uint16_t NewPYData;
extern float fromPYvalues[PYNUM_TOFROM_FLOATS];
extern PYSendFloats_t DataToPython;
extern char PYsenddata[PYNUM_TOFROM_FLOATS*4+2];
extern uint16_t newLinuxCommands;
extern float LinuxCommands[CMDNUM_FROM_FLOATS];
//LLA: OpenMV camera data, filled in by the SerialB receive interrupt in F28379dSerial.c.
//Each array is 9 floats: (area, column, row) of the 3 largest blobs. area = 0 means not seen.
//Threshold1 = ball color, Threshold2 = hole color. NewCAMData flags go to 1 when a new packet arrives.
extern uint16_t NewCAMDataThreshold1;
extern float fromCAMvaluesThreshold1[CAMNUM_FROM_FLOATS];
extern CAMRecFloats_t DataFromCameraThreshold1;
extern uint16_t NewCAMDataThreshold2;
extern float fromCAMvaluesThreshold2[CAMNUM_FROM_FLOATS];
extern CAMRecFloats_t DataFromCameraThreshold2;

//Ex 7) pose. Wr and Rwh are the starting values from the manual
float Wr = 0.173; //robot width (m)
float Rwh = 0.0593; //wheel radius (m)
float LeftWheel_1 = 0.0; //wheel angles 4 ms ago (rad)
float RightWheel_1 = 0.0;
float omegaR = 0.0; //wheel speeds (rad/s)
float omegaL = 0.0;
float omegaAvg = 0.0;
float xdot = 0.0; //robot speed in x and y (m/s)
float ydot = 0.0;
float xdot_1 = 0.0; //same, 4 ms ago
float ydot_1 = 0.0;

//Ex 8) wall following. Distances are in mm
float KPright = 0.001; //right wall gain: how hard it steers back to ref_right; raise if it drifts off the wall, lower if it zigzags
float KPfront = 0.0003; //front wall (left turn) gain: how hard it turns left at a wall; raise if it turns too late/wide, lower if it spins too sharply. Manual: 0.0002, raised so it turns harder
float ref_right = 200.0; //distance to keep from the right wall
float ref_front = 1400.0; //front distance the left turn aims for
float threshold1 = 350.0; //front wall closer than this, start turning left. Manual: 300, raised so it turns earlier
float threshold2 = 700.0; //front wall farther than this, go back to right wall following
float turn_saturation = 0.35; //largest turn allowed while wall following; raise if corners are too wide, lower if turns are jerky. Started at 0.5, lowered for smoother turns

float vel_right = 0.25; //speed while right wall following (m/s)
float vfront = 0.25; //speed while turning left (m/s)
float distright = 0.0; //right sensor reading
float distfront = 0.0; //front sensor reading

int16_t right_wall_follow = 0; //1 = follow right wall, 0 = turn left

float max_speed = 2.0 //m/s
float max_dist = 1; //m

//our function predefinitions
__interrupt void ADCA_ISR (void);
void init_eQEPs(void);
float readEncLeft(void);
float readEncRight(void);
void setEPWM2A(float controleffort);
void setEPWM2B(float controleffort);
//-----------------------------------------------------

 //BEGIN motion declarations ---------- path planning / motion (Lucas). Bodies at the end of the file.
//Arena frame: origin = start corner, +x along the first lane, +y to the robot's left. Meters, radians (bearing + = CCW).
//what a motion function (turnTo, goToPoint, sweepStep, ...) returns each tick:
#define MOTION_RUNNING 0       //still moving, call it again next tick
#define MOTION_DONE    1       //reached its goal and stopped, move on to the next step
#define MOTION_BLOCKED 2       //wall in the way (go to point) / no room for another lane (sweep)
#define ARENA_SIZE   3.6576  //12 ft (m)

//LLA: tuning values. GUI slots printPY3-8 set drive_speed, Kh, turn_max, KPturn, goal_tol, wall_stop_mm (0 = keep); the rest change here
float drive_speed = 0.25;      //cruise speed (m/s)
float Kh = 0.6;          //heading gain: how hard it steers toward the target heading; raise if it drifts off course, lower if it wobbles side to side
float turn_max = 0.25;   //largest turn the motion functions can command (m/s); raise if turns are too slow, lower if it spins/overshoots
float lane_width = 0.30;     //lane spacing (m), set from the camera footprint
float wall_stop_mm = 250.0;   //stop this far from the front wall (mm)
float goal_tol = 0.05;        //goToPoint counts as arrived within this distance of the goal (m); raise if it circles the goal, lower for more precise stops
float front_sensor_offset = 0.10;  //front sensor ahead of robot center (m), MEASURE
float right_sensor_offset = 0.09;  //right sensor right of robot center (m), MEASURE
float x_start = 0.15;         //start pose of robot center (m), MEASURE
float y_start = 0.15;
float bearing_offset = 0.0; //added to odometry bearing; set by pose reset and wall re-zero
float setup_x = 0.0;  //setupPoint() writes the spot to stand (m) here
float setup_y = 0.0;
float setup_h = 0.0;  //heading to face there (rad)
int16_t wallfollow_on = 0;  //1 = old Lab 6 right-wall following (overwrites Vref/turn)
int16_t sweep_phase = 0;    //sweep: 0 lane, 1 wall re-zero, 2 U-turn, 3 done
int16_t lane = 0;        //sweep lane (even = +x, odd = -x)
extern float ball_x, ball_y, hole_x, hole_y; //Grace's globals (defined below SWI_isr), filled by vision
//LLA: camera blobs, filled by readCamera() every tick. Image is 160 x 120 (QQVGA), the OpenMV script only looks at rows 60-119
float ball_area = 0.0;  //largest ball blob in the newest packet: area (pixels), 0 = not in that packet
float ball_col = 0.0;   //column of its center, 0 = left edge, 159 = right edge (kept from the last packet that saw it)
float ball_row = 0.0;   //row of its center, 0 = top, 119 = bottom; bigger row = closer to the robot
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
int16_t cam_frames = 3;    //packets in a row needed to change seen; raise if one bad frame still flips it, lower if it reacts too slowly
int16_t cam_timeout = 50;  //no packet for this many ticks (50 x 4 ms = 200 ms) = camera unplugged/stuck, so seen = 0

float clampf(float v, float lo, float hi); //keep v between lo and hi
float wrapAngle(float a);      //keep an angle between -pi and pi, so turns go the short way
float snapToWall(float now, float meas); //wall re-zero: returns the sensor value if within 0.5 m of odometry, else the old value
void fixFromWall(float a, float d); //fix x or y from the wall in direction a that is d m away
float distToWallAhead(float a); //how far the arena wall is in direction a, from odometry (m)
void motionTick(void); //run first every tick: sets the start pose on tick 0 and Vref/turn to Python's values
void readCamera(void); //run every tick after motionTick: saves the newest ball and hole blobs and whether each is seen
void stopRobot(void);          //Vref = turn = 0 for this tick
void resetPose(void); //set the robot's position to (x_start, y_start) facing +x
void driveHeading(float heading, float speed); //drive forward while steering to hold a heading
int16_t turnTo(float heading); //turn in place to face a heading; DONE when lined up
int16_t driveToWall(float heading, float speed, float stop_mm); //drive straight until the front wall is stop_mm away; DONE there
int16_t uTurn(float lane_heading, int16_t left, float lane_w); //end-of-lane turn: 90 deg, shift one lane, 90 deg; BLOCKED if no room
int16_t goToPoint(float xg, float yg, float speed); //turn toward (xg, yg) and drive there; DONE within goal_tol, BLOCKED by a wall
float setupPoint(); //math only: spot 'back' m behind the ball, facing the hole, into setup_x/y/h; 0 if too close to a wall
int16_t sweepStep(void); //lawnmower sweep of the arena, one step per tick; DONE when covered
void sweepReset(void); //start the sweep over from the first lane
void rezeroFrontWall(float heading); //stopped facing a wall: fix x or y from the front sensor
void rezeroRightWall(float heading, float win); //driving along a wall on the right: fix position and bearing from the right sensor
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

void main(void)
{
    // PLL, WatchDog, enable Peripheral Clocks
    // This example function is found in the F2837xD_SysCtrl.c file.
    InitSysCtrl();

    InitGpio();
	
	// Blue LED on LaunchPad
    GPIO_SetupPinMux(31, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(31, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO31 = 1;

	// Red LED on LaunchPad
    GPIO_SetupPinMux(34, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(34, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO34 = 1;

	// LED1 and PWM Pin
    GPIO_SetupPinMux(22, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO22 = 1;
	
	// LED2
    GPIO_SetupPinMux(94, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(94, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO94 = 1;

	// LED3
    GPIO_SetupPinMux(95, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(95, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO95 = 1;

	// LED4
    GPIO_SetupPinMux(97, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(97, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO97 = 1;

	// LED5
    GPIO_SetupPinMux(111, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(111, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO111 = 1;

	// LED6
    GPIO_SetupPinMux(130, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(130, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO130 = 1;

	// LED7	
    GPIO_SetupPinMux(131, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(131, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO131 = 1;

	// LED8
    GPIO_SetupPinMux(25, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(25, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO25 = 1;

	// LED9
    GPIO_SetupPinMux(26, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(26, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;

	// LED10
    GPIO_SetupPinMux(27, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(27, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO27 = 1;

	// LED11	
    GPIO_SetupPinMux(60, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(60, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;

	// LED12	
    GPIO_SetupPinMux(61, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(61, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;

	// LED13
    GPIO_SetupPinMux(157, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(157, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO157 = 1;

	// LED14
    GPIO_SetupPinMux(158, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(158, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO158 = 1;
	
	// LED15
    GPIO_SetupPinMux(159, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(159, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO159 = 1;

	// LED16
    GPIO_SetupPinMux(160, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(160, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPFCLEAR.bit.GPIO160 = 1;

    //WIZNET Reset
    GPIO_SetupPinMux(0, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(0, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO0 = 1;

    //ESP8266 Reset
    GPIO_SetupPinMux(1, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(1, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO1 = 1;

	//SPIRAM  CS  Chip Select
    GPIO_SetupPinMux(19, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(19, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO19 = 1;

    //DRV8874 #1 DIR  Direction
    GPIO_SetupPinMux(29, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(29, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO29 = 1;

    //DRV8874 #2 DIR  Direction
    GPIO_SetupPinMux(32, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(32, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO32 = 1;

    //DAN28027  CS  Chip Select
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO9 = 1;
	
    //MPU9250  CS  Chip Select
    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
	
	//WIZNET  CS  Chip Select
    GPIO_SetupPinMux(125, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(125, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDSET.bit.GPIO125 = 1;
	
    //PushButton 1
    GPIO_SetupPinMux(4, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(4, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 2
    GPIO_SetupPinMux(5, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(5, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 3
    GPIO_SetupPinMux(6, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(6, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 4
    GPIO_SetupPinMux(7, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(7, GPIO_INPUT, GPIO_PULLUP);
	
	//Joy Stick Pushbutton
    GPIO_SetupPinMux(8, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(8, GPIO_INPUT, GPIO_PULLUP);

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
    EALLOW;  // This is needed to write to EALLOW protected registers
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
    PieVectTable.ADCA1_INT = &ADCA_ISR; //Ex 1) ADCA1 runs ADCA_ISR


    PieVectTable.EMIF_ERROR_INT = &SWI_isr;

    PieVectTable.CANB0_INT = &can_isr;

    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 1000);      // DISTANCE SENSING TIMER
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 20000);     // CAMERA SENSING TIMER  
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 40000);     // Not in use atm 

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);
	init_serialSCIB(&SerialB,115200); //OpenMV camera on SerialB (GPIO10/11), from the Nov 19 course update
    init_eQEPs(); //Ex 2) encoder setup
    setupSpib();

    //Ex 3) EPWM2 from Lab 3, 20 kHz PWM for the motors
    // EPWM2A = right motor, EPWM2B = left motor. 50% duty = stopped
    EPwm2Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero
    EPwm2Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 3; //free run, keeps going at breakpoints
    EPwm2Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm2Regs.TBCTL.bit.CLKDIV = 0; //clock divide by 1
    EPwm2Regs.TBCTR = 0; //start the counter at 0
    EPwm2Regs.TBPRD = 2500; //50MHz / 2500 = 20kHz
    EPwm2Regs.CMPA.bit.CMPA = 0; // A: start at 0% duty
    EPwm2Regs.CMPB.bit.CMPB = 0; // B: start at 0% duty
    EPwm2Regs.AQCTLA.bit.CAU = 1; // A: clear pin at CMPA
    EPwm2Regs.AQCTLB.bit.CBU = 1; // B: clear pin at CMPB
    EPwm2Regs.AQCTLA.bit.ZRO = 2; // A: set pin at zero
    EPwm2Regs.AQCTLB.bit.ZRO = 2; // B: set pin at zero

    //Ex 1) EPWM5 from Lab 4, triggers ADCA every 1 ms
    EALLOW;
    EPwm5Regs.ETSEL.bit.SOCAEN = 0; // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3; // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2; // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1; // Generate pulse on 1st event (“pulse” is the same as “trigger”)
    EPwm5Regs.TBCTR = 0x0; // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0; // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0; // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000; // 1 ms period (50MHz / 50000 = 1kHz)
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1; //enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; //unfreeze, and enter up count mode
    EDIS;
    //end of EPWM5 setup


    //Ex 1) ADC setup from Lab 4
    EALLOW;
    //write configurations for all ADCs ADCA, ADCB, ADCC, ADCD
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcbRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdccRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcdRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCB, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCD, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    //Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    //power up the ADCs
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    //delay for 1ms to allow ADC time to power up
    DELAY_US(1000);
    //Select the channels to convert and end of conversion flag
    //Ex 1) ADCA reads the joystick. SOC0 = A2 (X), SOC1 = A3 (Y), both triggered by EPWM5
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2; //SOC0 converts ADCINA2 (joystick X)
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 0x0D;// EPWM5 ADCSOCA (13 = 0x0D) triggers SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3; //SOC1 converts ADCINA3 (joystick Y)
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL =  0x0D;// EPWM5 ADCSOCA triggers SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //SOC1 is last, so ADCA1 fires after both are done
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared

    //ADCB microphone from Lab 4. Not used in Lab 6 (EPWM7 is not set up)
    AdcbRegs.ADCSOC0CTL.bit.CHSEL = 4; //SOC0 converts ADCINB4 (microphone)
    AdcbRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcbRegs.ADCSOC0CTL.bit.TRIGSEL = 0x11; // EPWM7 ADCSOCA (17 = 0x11) triggers SOC0
    AdcbRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //SOC0 sets the ADCB1 flag
    AdcbRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    //end of ADC setup

    //Ex 3) GPIO2 = EPWM2A, GPIO3 = EPWM2B (mux index 1)
    GPIO_SetupPinMux(2, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(3, GPIO_MUX_CPU1, 1);
	
    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.  
    IER |= M_INT1;
	IER |= M_INT6;
    IER |= M_INT8;  // SCIC SCID
    IER |= M_INT9;  // SCIA  CANB
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;

    // Enable TINT0 in the PIE: Group 1 interrupt 7
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
	// Enable SWI in the PIE: Group 12 interrupt 9
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1;
	PieCtrlRegs.PIEIER6.bit.INTx3 = 1;  //SPiB
    // Enable CANB in the PIE: Group 9 interrupt 7
    PieCtrlRegs.PIEIER9.bit.INTx7 = 1;
    // Enable the CAN interrupt signal
    CanbRegs.CAN_GLB_INT_EN.bit.GLBINT0_EN = 1;

    //Ex 1) enable ADCA1 in the PIE (group 1, interrupt 1)
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;

	
	init_serialSCIC(&SerialC,115200);
	init_serialSCID(&SerialD,115200);
    // Enable global Interrupts and higher priority real-time debug events
    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM
    
	SetCANMessagesForIRSensor();
	
    // IDLE loop. Just sit and loop forever (optional):
    while(1)
    {
        if (UARTPrint == 1 ) {
			//serial_printf(&SerialA,"Num Timer2:%ld Num SerialRX: %ld\r\n",numTimer2calls,numRXA);
			// serial_printf(&SerialA,"a:%.3f,%.3f,%.3f  g:%.3f,%.3f,%.3f\r\n",accelx,accely,accelz,gyrox,gyroy,gyroz);
			// serial_printf(&SerialA,"D1 %ld D2 %ld",dis_1,dis_3);
            // serial_printf(&SerialA," St1 %ld St2 %ld\n\r",measure_status_1,measure_status_3);
			//serial_printf(&SerialA,"a:%.3f,%.3f,%.3f  g:%.3f,%.3f,%.3f\r\n",accelx,accely,accelz,gyrox,gyroy,gyroz);
			//serial_printf(&SerialA,"D1 %ld D2 %ld",dis_1,dis_3);
            //serial_printf(&SerialA,"St1 %ld St2 %ld\n\r",measure_status_1,measure_status_3); //Ex 1) CAN sensor status, 0 = good
			//serial_printf(&SerialA,"JoyX %.2f JoyY %.2f\r\n",yk0,yk1); //Ex 1) filtered joystick (V)

            //serial_printf(&SerialA,"LW Rad %.2f RW Rad %.2f\r\n",LeftWheel,RightWheel); //Ex 2) one wheel turn should read 2pi
            //serial_printf(&SerialA,"LW Dist %.2f RW Dist %.2f\r\n",LW_dist,RW_dist); //Ex 2) wheel distance (m)
            serial_printf(&SerialA,"vRef %.2f uL %.2f uR %.2f vL %.2f vR %.2f\r\n",Vref, uLeft, uRight, VLeftK, VRightK); //Ex 4) target speed, motor commands and wheel speeds (m/s)

            UARTPrint = 0;
        }
    }
}

// cpu_timer0_isr - CPU Timer0 ISR
__interrupt void cpu_timer0_isr(void)
{
    numTimer0calls++;
    //Ex 1) the IMU read moved from here to ADCA_ISR

//    if ((numTimer0calls%50) == 0) {
//        PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Manually cause the interrupt for the SWI
//    }

    if ((numTimer0calls%250) == 0) {
        displayLEDletter(LEDdisplaynum);
        LEDdisplaynum++;
        if (LEDdisplaynum == 0xFFFF) {  // prevent roll over exception
            LEDdisplaynum = 0;
        }
    }
	
    //if ((numTimer0calls%50) == 0) {
	//	// Blink LaunchPad Red LED
	//	GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
    //}


    // Acknowledge this interrupt to receive more interrupts from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// cpu_timer1_isr - CPU Timer1 ISR
__interrupt void cpu_timer1_isr(void)
{
		
    numTimer1calls++;
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void)
{
	// Blink LaunchPad Blue LED
    //GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;

    numTimer2calls++;
	
	if ((numTimer2calls % 10) == 0) {
//		UARTPrint = 1;
	}
}

void setupSpib(void) //Call this function in main() somewhere after the DINT; line of code.
{
    int16_t temp = 0;
    //Step 1.
    // cut and paste here all the SpibRegs initializations you found for part 3. Make sure the TXdelay in between each transfer to 0. Also donâ€™t forget to cut and paste the GPIO settings for GPIO9, 63, 64, 65, 66 which are also a part of the SPIB setup.
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0); // Set as GPIO9 and used as DAN28027 SS
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO9 an Output Pin
    GpioDataRegs.GPASET.bit.GPIO9 = 1; //Initially Set GPIO9/SS High so DAN28027 is not selected

    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0); // Set as GPIO66 and used as MPU-9250 SS
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO66 an Output Pin
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; //Initially Set GPIO66/SS High so MPU-9250 is not selected

    GPIO_SetupPinMux(63, GPIO_MUX_CPU1, 15); //Set GPIO63 pin to SPISIMOB
    GPIO_SetupPinMux(64, GPIO_MUX_CPU1, 15); //Set GPIO64 pin to SPISOMIB
    GPIO_SetupPinMux(65, GPIO_MUX_CPU1, 15); //Set GPIO65 pin to SPICLKB

    EALLOW;
    GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0; // Enable Pull-ups on SPI PINs Recommended by TI for SPI Pins
    GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;
    GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;
    GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    EDIS;

    // ---------------------------------------------------------------------------
    SpibRegs.SPICCR.bit.SPISWRESET = 0; // Put SPI in Reset

    SpibRegs.SPICTL.bit.CLK_PHASE = 1; //This happens to be the mode for both the DAN28027 and
    SpibRegs.SPICCR.bit.CLKPOLARITY = 0; //The MPU-9250, Mode 01.
    SpibRegs.SPICTL.bit.MASTER_SLAVE = 1; // Set to SPI Master
    SpibRegs.SPICCR.bit.SPICHAR = 0xF; // Set to transmit and receive 16-bits each write to SPITXBUF
    SpibRegs.SPICTL.bit.TALK = 1; // Enable transmission
    SpibRegs.SPIPRI.bit.FREE = 1; // Free run, continue SPI operation
    SpibRegs.SPICTL.bit.SPIINTENA = 0; // Disables the SPI interrupt

    SpibRegs.SPIBRR.bit.SPI_BIT_RATE = 49; // Set SCLK bit rate to 1 MHz so 1us period. SPI base clock is
    // 50MHZ. And this setting divides that base clock to create SCLKâ€™s period
    SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason

    SpibRegs.SPIFFTX.bit.SPIRST = 1;// Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    SpibRegs.SPIFFTX.bit.SPIFFENA = 1; // Enable SPI FIFO enhancements
    SpibRegs.SPIFFTX.bit.TXFIFO = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set

    SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFIENA = 1; // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL

    //SpibRegs.SPIFFCT.bit.TXDLY = 16; //Set delay between transmits to 16 spi clocks. Needed by DAN28027 chip
    SpibRegs.SPIFFCT.bit.TXDLY = 0;

    SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset

    SpibRegs.SPIFFTX.bit.TXFIFO = 1; // Release transmit FIFO from reset.
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    SpibRegs.SPICTL.bit.SPIINTENA = 1; // Enables SPI interrupt. !! I dont think this is needed. Need to Test

    SpibRegs.SPIFFRX.bit.RXFFIL =16; //Interrupt Level to 16 words or more received into FIFO causes interrupt. This is just the initial setting for the register. Will be changed below

    //-----------------------------------------------------------------------------------------------------------------

    //Step 2.
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x13,0x14,0x15,0x16
    // 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C 0x1D, 0x1E, 0x1F. Use only one SS low to high for all these writes
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low


    // Perform the number of needed writes to SPITXBUF to write to all 13 registers. Remember we are sending 16-bit transfers, so two registers at a time after the first 16-bit transfer.
    // To address 00x13 write 0x00
    SpibRegs.SPITXBUF = (0x1300 | 0x0000);
    // To address 00x14 write 0x00
    // To address 00x15 write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // To address 00x16 write 0x00
    // To address 00x17 write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // To address 00x18 write 0x00
    // To address 00x19 write 0x13
    SpibRegs.SPITXBUF = (0x0000 | 0x0013);
    // To address 00x1A write 0x02
    // To address 00x1B write 0x00
    SpibRegs.SPITXBUF = (0x0200 | 0x0000);
    // To address 00x1C write 0x08
    // To address 00x1D write 0x06
    SpibRegs.SPITXBUF = (0x0800 | 0x0006);
    // To address 00x1E write 0x00
    // To address 00x1F write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);

    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST !=7);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    // ???? read the additional number of garbage receive values off the RX FIFO to clear out the RX FIFO
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //Step 3.
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x23,0x24,0x25,0x26
    // 0x27, 0x28, 0x29. Use only one SS low to high for all these writes
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low

    // Perform the number of needed writes to SPITXBUF to write to all 7 registers
    // To address 00x23 write 0x00
    SpibRegs.SPITXBUF = (0x2300 | 0x0000);
    // To address 00x24 write 0x40
    // To address 00x25 write 0x8C
    SpibRegs.SPITXBUF = (0x4000 | 0x008C);
    // To address 00x26 write 0x02
    // To address 00x27 write 0x88
    SpibRegs.SPITXBUF = (0x0200 | 0x0088);
    // To address 00x28 write 0x0C
    // To address 00x29 write 0x0A
    SpibRegs.SPITXBUF = (0x0C00 | 0x000A);

    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST !=4);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    // ???? read the additional number of garbage receive values off the RX FIFO to clear out the RX FIFO
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //Step 4.
    // perform a single 16-bit transfer to initialize MPU-9250 register 0x2A
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    // Write to address 0x2A the value 0x81
    SpibRegs.SPITXBUF = (0x2A00 | 0x0081);
    // wait for one byte to be received
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);

    // The Remainder of this code is given to you and you do not need to make any changes.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3800 | 0x0001); // 0x3800
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3A00 | 0x0001); // 0x3A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6400 | 0x0001); // 0x6400
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6700 | 0x0003); // 0x6700
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6A00 | 0x0020); // 0x6A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6B00 | 0x0001); // 0x6B00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7500 | 0x0071); // 0x7500
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7700 | 0x00EB); // 0x7700
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7800 | 0x0012); // 0x7800
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7A00 | 0x0010); // 0x7A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7B00 | 0x00FA); // 0x7B00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7D00 | 0x0021); // 0x7D00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x0050); // 0x7E00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);

    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR=1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR=1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}


void init_eQEPs(void) {
    // setup eQEP1 pins for input
    EALLOW;
    //Disable internal pull-up for the selected output pins for reduced power consumption
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 1; // Disable pull-up on GPIO20 (EQEP1A)
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 1; // Disable pull-up on GPIO21 (EQEP1B)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 2; // Qual every 6 samples
    EDIS;
    // This specifies which of the possible GPIO pins will be EQEP1 functional pins.
    // Comment out other unwanted lines.
    GPIO_SetupPinMux(20, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(21, GPIO_MUX_CPU1, 1);
    EQep1Regs.QEPCTL.bit.QPEN = 0; // make sure eqep in reset
    EQep1Regs.QDECCTL.bit.QSRC = 0; // Quadrature count mode
    EQep1Regs.QPOSCTL.all = 0x0; // Disable eQep Position Compare
    EQep1Regs.QCAPCTL.all = 0x0; // Disable eQep Capture
    EQep1Regs.QEINT.all = 0x0; // Disable all eQep interrupts
    EQep1Regs.QPOSMAX = 0xFFFFFFFF; // use full range of the 32 bit count
    EQep1Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend in Code Composer
    EQep1Regs.QPOSCNT = 0;
    EQep1Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
    // setup QEP2 pins for input
    EALLOW;
    //Disable internal pull-up for the selected output pinsfor reduced power consumption
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 1; // Disable pull-up on GPIO54 (EQEP2A)
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 1; // Disable pull-up on GPIO55 (EQEP2B)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 2; // Qual every 6 samples
    EDIS;
    GPIO_SetupPinMux(54, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2A
    GPIO_SetupPinMux(55, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2B
    EQep2Regs.QEPCTL.bit.QPEN = 0; // make sure qep reset
    EQep2Regs.QDECCTL.bit.QSRC = 0; // Quadrature count mode
    EQep2Regs.QPOSCTL.all = 0x0; // Disable eQep Position Compare
    EQep2Regs.QCAPCTL.all = 0x0; // Disable eQep Capture
    EQep2Regs.QEINT.all = 0x0; // Disable all eQep interrupts
    EQep2Regs.QPOSMAX = 0xFFFFFFFF; // use full range of the 32 bit count.
    EQep2Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend
    EQep2Regs.QPOSCNT = 0;
    EQep2Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
    }

//Ex 1) runs every 1 ms after both joystick conversions finish
__interrupt void ADCA_ISR (void) {
    adca0result = AdcaResultRegs.ADCRESULT0;
    adca1result = AdcaResultRegs.ADCRESULT1;
    //joystick X (A2) and Y (A3) to volts, 0 to 3 V
    xk0 = adca0result* (3.0/4096.0);
    xk1 = adca1result* (3.0/4096.0);

    //newest sample goes in index 0
    xk0_array[0] = xk0;
    xk1_array[0] = xk1;

    //filter both axes
    yk0 = 0;
    yk1 = 0;
    for (int i =0; i<=21;i++){
        yk0 += b[i]*xk0_array[i];
        yk1 += b[i]*xk1_array[i];
    }

    //shift old samples back one spot
    for (int i =21; i>0;i--){
        xk0_array[i] = xk0_array[i-1];
        xk1_array[i] = xk1_array[i-1];
    }

    //Ex 1) start the IMU read (moved here from Timer0)
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // MPU-9250 slave select low
    SpibRegs.SPIFFRX.bit.RXFFIL = 8; // SPIB_isr runs after 8 words come back
    SpibRegs.SPITXBUF = 0xBA00; // read starting at 0x3A (accel, temp, gyro)
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;

    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

//------------------------------------------------------------------------------------------------

int16_t spivalue1 = 0;
int16_t spivalue2 = 0;
int16_t spivalue3 = 0;
__interrupt void SPIB_isr(void) {
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    spivalue1 = SpibRegs.SPIRXBUF;
    accelx_raw = SpibRegs.SPIRXBUF;
    accely_raw = SpibRegs.SPIRXBUF;
    accelz_raw = SpibRegs.SPIRXBUF;
    spivalue2 = SpibRegs.SPIRXBUF;
    gyrox_raw = SpibRegs.SPIRXBUF;
    gyroy_raw = SpibRegs.SPIRXBUF;
    gyroz_raw = SpibRegs.SPIRXBUF;

    accelx = accelx_raw*(4.0/32767.0); // units: g
    accely = accely_raw*(4.0/32767.0);
    accelz = accelz_raw*(4.0/32767.0);

    gyrox = gyrox_raw*(250.0/32767.0); //units: degress/second
    gyroy = gyroy_raw*(250.0/32767.0);
    gyroz = gyroz_raw*(250.0/32767.0);

// This post of the SWI interrupt is only needed in Lab 6
// Comment out these next eight lines for Lab 7, the given code in Lab 7 performs the SWI Post and blinks the LEDs
	if ((SpibNumCalls % 4) == 0) {
		PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Software Trigger, Post, SWI interrupt.  
	}
	if ((numTimer0calls%50) == 0) {
		// Blink LaunchPad LEDs
		GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
	    GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;
    }


// In Lab7, Cut and Paste the Lab 7 code right here


    if ((SpibNumCalls % 200) == 0) {
        UARTPrint = 1;
    }
    SpibNumCalls++;

    SpibRegs.SPIFFRX.bit.RXFFOVFCLR=1;  // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR=1;  // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;

}


//-----------------

//Toggle between turning left and right in sweep  
// SWI_isr,  Using this interrupt as a Software started interrupt
__interrupt void SWI_isr(void) {
    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
    // making it lower priority than all other Hardware interrupts.  
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm("       NOP");                    // Wait one cycle
    EINT;                                 // Clear INTM to enable interrupts
    //Ex 2) wheel angles (rad) and distances (m)
    LeftWheel = readEncLeft();
    RightWheel = readEncRight();
    //init state : SWEEP 

    motionTick(); //Vref/turn start each tick at Python's values (0 if none), then the states can overwrite them
    readCamera(); //newest ball/hole blobs, before the states so they see this tick's camera data
    //LLA: readCamera() clears NewCAMDataThreshold1/2, so a state never sees them at 1. States use ball_seen/hole_seen
    //LLA: (and ball_col/row/area, hole_col/row/area) instead of checking the flags themselves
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
 
    LW_dist = LeftWheel/LW_RadperMeter;
    RW_dist = RightWheel/RW_RadperMeter;

    //Ex 3) speed (m/s) = change in position / 4 ms
    PosLeft_K = LW_dist;
    PosRight_K = RW_dist;
    VLeftK = (PosLeft_K - PosLeft_K_1)/0.004;
    VRightK = (PosRight_K - PosRight_K_1)/0.004;


    //Ex 8) bad sensor reading = max distance
    if (measure_status_1 == 0) {
        distright = dis_1;
    } else {
        distright = 1400; // set to max reading if error
    }
    if (measure_status_3 == 0) {
        distfront = dis_3;
    } else {
        distfront = 1400; // set to max reading if error
    }

    //Ex 8) wall following, sets turn and Vref before the PI runs
    if (wallfollow_on == 0) {
        //Lab 6 wall following off by default: it overwrote the states' Vref/turn every tick
    } else if (right_wall_follow == 1) {
        turn = KPright*(ref_right - distright); //P control on the right wall distance
        Vref = vel_right;
        if (distfront < threshold1) right_wall_follow = 0; //front wall near, turn left
    } else {
        turn = KPfront*(ref_front - distfront); //P control on the front distance, turns left
        Vref = vfront;
        if (distfront > threshold2) right_wall_follow = 1; //front clear, back to right wall
    }
    if (wallfollow_on != 0) {
        //LLA: limit turn so a big distance error can't spin the robot
        if (turn > turn_saturation) turn = turn_saturation;
        if (turn < -turn_saturation) turn = -turn_saturation;
    }

    //Ex 5) turn error
    eTurn = turn + (VLeftK - VRightK);

    //Ex 4) PI left wheel. Integral uses the trapezoid rule
    //eLeftK = Vref - VLeftK; //Ex 4 only, before steering
    eLeftK = Vref - VLeftK - KPturn*eTurn; //Ex 5) add steering
    ILeftK = ILeftK_1 + 0.004*(eLeftK+eLeftK_1)/2;
    uLeft = Kp*eLeftK + Ki*ILeftK;
    //Ex 4) PI right wheel
    //eRightK = Vref - VRightK; //Ex 4 only, before steering
    eRightK = Vref - VRightK + KPturn*eTurn; //Ex 5) add steering
    IRightK = IRightK_1 + 0.004*(eRightK+eRightK_1)/2;
    uRight = Kp*eRightK + Ki*IRightK;

    //Ex 4) anti-windup. If saturated, shrink the integral instead of growing it
    if (uLeft > 10 || uLeft < -10) ILeftK = ILeftK_1*0.95;
    if (uRight > 10 || uRight < -10) IRightK = IRightK_1*0.95;

    //Ex 3) send the motor commands
    setEPWM2A(uRight);
    setEPWM2B(uLeft);

    //Ex 3) save positions for next time. They start at 0 like the encoders
    PosLeft_K_1 = PosLeft_K;
    PosRight_K_1 = PosRight_K;

    //Ex 4) save previous values
    eLeftK_1 = eLeftK;
    eRightK_1 = eRightK;
    ILeftK_1 = ILeftK;
    IRightK_1 = IRightK;

    //LLA: Ex 6) new packet from Python: save printPY3-8. Vref/turn set here don't last:
    //LLA: motionTick() sets them again from fromPYvalues at the start of every tick
    if (NewPYData == 1) {
        NewPYData = 0;
        Vref = fromPYvalues[0];
        turn = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
        //LLA: printPY3-8 = tuning values from the GUI, so they can be changed while driving on Wi-Fi.
        //LLA: 0 (or less) = keep the current value, so a GUI box left at 0 can't zero a gain and stop the robot
        if (printPY3 > 0.0) drive_speed = printPY3;  //cruise speed (m/s)
        if (printPY4 > 0.0) Kh = printPY4;           //heading gain
        if (printPY5 > 0.0) turn_max = printPY5;     //largest turn the motion functions command
        if (printPY6 > 0.0) KPturn = printPY6;       //Lab 6 turn gain (wheel PI steering)
        if (printPY7 > 0.0) goal_tol = printPY7;     //goToPoint arrive distance (m)
        if (printPY8 > 0.0) wall_stop_mm = printPY8; //stop this far from the front wall (mm)
    }
    //send pose, ball, hole and status to Python every 52 ms
    if((numSWIcalls%13) == 0) { // 4*13 = 52ms
        DataToPython.floatData[0] = x;
        DataToPython.floatData[1] = y;
        DataToPython.floatData[2] = bearing;
        DataToPython.floatData[3] = ball_x; //0,0 = not found yet
        DataToPython.floatData[4] = ball_y;
        DataToPython.floatData[5] = hole_x;
        DataToPython.floatData[6] = hole_y;
        DataToPython.floatData[7] = 10.0*curr_state + sweep_phase; //status
        //LLA: all 8 slots used, so ball/hole col/row/area are not sent yet; needs a bigger PYNUM_TOFROM_FLOATS (see notes)
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i=0;i<PYNUM_TOFROM_FLOATS*4;i++) {
            if (i%2==0) {
                PYsenddata[i+2] = DataToPython.rawData[i/2] & 0xFF;
            } else {
                PYsenddata[i+2] = (DataToPython.rawData[i/2]>>8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4*PYNUM_TOFROM_FLOATS + 2);
    }
    
    //Ex 7) pose (x, y, bearing)
    omegaL = (LeftWheel - LeftWheel_1)/0.004; //wheel speeds (rad/s)
    omegaR = (RightWheel - RightWheel_1)/0.004;
    omegaAvg = 0.5*(omegaR + omegaL);

    bearing = (Rwh/Wr)*(RightWheel - LeftWheel) + bearing_offset; //rad // + offset from pose reset / wall re-zero
    xdot = Rwh*omegaAvg*cos(bearing); //m/s
    ydot = Rwh*omegaAvg*sin(bearing);
    x = x + 0.004*(xdot + xdot_1)/2.0; //trapezoid rule, m
    y = y + 0.004*(ydot + ydot_1)/2.0;

    //Ex 7) save values for next time
    LeftWheel_1 = LeftWheel;
    RightWheel_1 = RightWheel;
    xdot_1 = xdot;
    ydot_1 = ydot;

    numSWIcalls++;

    DINT;

}

float hole_x = 0; 
float hole_y = 0; 

float ball_x = 0;
float ball_y = 0; 

bool ballFound = FALSE; 
bool holeFound = FALSE;

//int numSensed = 0; 
//bool toBeFound = false;
float wallThreshold = 400; //EDIT 
float turnMax = 0.30;   //EDIT

bool turnLeft = TRUE; 
int16_t state = 0; //drive vs turn state (for sweep)

int16_t laneNum = 0;   //count how many lanes have occurred 
int16_t maxLanes = 6; //EDIT


void checkCamera(void);
//------------

void checkCamera(void) {
    //IF COLOR ONE SENSED, recieve (Area, X, Y), (Area, X, Y), (Area, X, Y)
                //ASSUME: (Area, X, Y), 000 , 000
    //Threshold 1 = GREEN = Ball
    if (NewCAMDataThreshold1 == 1) { //THIS CHECKS COLOR 1
        NewCAMDataThreshold1 = 0;
        //numSensed++; 
        //toBeFound == TRUE; 
        ballFound = TRUE; 
        fromCAMvaluesThreshold1[0] = DataFromCameraThreshold1.floatData[0];
        fromCAMvaluesThreshold1[1] = DataFromCameraThreshold1.floatData[1];
        fromCAMvaluesThreshold1[2] = DataFromCameraThreshold1.floatData[2];
        fromCAMvaluesThreshold1[3] = DataFromCameraThreshold1.floatData[3];
        fromCAMvaluesThreshold1[4] = DataFromCameraThreshold1.floatData[4];
        fromCAMvaluesThreshold1[5] = DataFromCameraThreshold1.floatData[5];
        fromCAMvaluesThreshold1[6] = DataFromCameraThreshold1.floatData[6];
        fromCAMvaluesThreshold1[7] = DataFromCameraThreshold1.floatData[7];
        fromCAMvaluesThreshold1[8] = DataFromCameraThreshold1.floatData[8];
    }

     //Threshold 2 = RED = HOLE
    //IF COLOR TWO SENSED, recieve (Area, X, Y), (Area, X, Y), (Area, X, Y)
    if (NewCAMDataThreshold2 == 1) { // THIS CHECKS COLOR 2
        NewCAMDataThreshold2 = 0;
        //numSensed++;
        //toBeFound == TRUE; 
        holeFound = TRUE; 
        fromCAMvaluesThreshold2[0] = DataFromCameraThreshold2.floatData[0];
        fromCAMvaluesThreshold2[1] = DataFromCameraThreshold2.floatData[1];
        fromCAMvaluesThreshold2[2] = DataFromCameraThreshold2.floatData[2];
        fromCAMvaluesThreshold2[3] = DataFromCameraThreshold2.floatData[3];
        fromCAMvaluesThreshold2[4] = DataFromCameraThreshold2.floatData[4];
        fromCAMvaluesThreshold2[5] = DataFromCameraThreshold2.floatData[5];
        fromCAMvaluesThreshold2[6] = DataFromCameraThreshold2.floatData[6];
        fromCAMvaluesThreshold2[7] = DataFromCameraThreshold2.floatData[7];
        fromCAMvaluesThreshold2[8] = DataFromCameraThreshold2.floatData[8];
    }
}


//G: lawnmower sweep ------------------------------
void runRobotSweep(void) {
    checkCamera(); //maybe update ballFound and holeFound
    
    int init_bearing = 0; 
    
    switch (state) {
    case 0: { // drive straight
        if (distfront < wallThreshold) {
            init_bearing = bearing; 
            state = 1; //turn
        }
        Vref = 0.25; 
        turn = 0;  

        break;
    } case 1: { //turn
        Vref = 0.1;
        if (turnLeft) {
            turn = 0.25; 
        } else {
            turn = -0.25; 
        }

        if (fabsf(bearing - init_bearing) >= PI) { // check if it turned 180 degrees? 
            turnLeft = !turnLeft; 
            laneNum++; 
            state = 0;
        }
        break; 
    }
    } //end switch

    //end case
    if ((ballFound && holeFound) || laneNum >= maxLanes) {
        Vref = 0.0;
        turn = 0.0;
        curr_state = HOME;
    }
}


//     checkCamera(); //this will potentially updated numSensed and toBeFound
//                     //background: we get row, column, area of the blob (two floats)
//     while (numSensed < 2) {
//         if (numSensed > 0 && toBeFound == true) { //stop, turn until centered, calculate that position (@ simi's code in this if statement)
//             toBeFound = false; 
//             //stop
//             Vref = 0.0;
//             //turn till centered
//             //calc posititon 
//         } else {
//             if (distfront < wallThreshold) { //if @ wall 
//                 if (turnLeft) { //TODO: tune these to achieve 180degree turn
//                     //turn 180 left 
//                     Vref = .1; 
//                     turnRate = 0.25;    //+ turns left
//                 } else {
//                     //turn 180 right 
//                     Vref = .1; 
//                     turnRate = -0.25;   // - turns right
//                 }
//                 laneNum++;
//             }//else: drive forward
//             Vref = 0.25; //m/s
//             turnRate = 0; 
//         }
//     }
//    curr_state = 20; //change state to HOME; 


//G: recalibrate in corner ------------------------------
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

    //rotate until ball in the center of the robot's camera
    turnTo(setup_h);

    //calculate speed based on how far the ball is 
    float push_speed = holetoball_dist*(max_speed/max_dist);

    //make sure not over max speed
    push_speed = fmin(push_speed, max_speed);

    driveHeading(setup_h, push_speed);

    //update state
    curr_state = 4; //stopped
}

float readEncLeft(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; //4294967295U
    raw = EQep1Regs.QPOSCNT;
    if (raw >= QEP_maxvalue/2) raw -= QEP_maxvalue; // I don't think this is needed and never true
    //Ex 2) 100 slits x 4 x 30:1 gears = 12000 counts per wheel turn.
    // Negative so forward reads positive
    return (raw*(-TWOPI/12000));
}
float readEncRight(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; //4294967295U -1 32bit signed int
    raw = EQep2Regs.QPOSCNT;
    if (raw >= QEP_maxvalue/2) raw -= QEP_maxvalue; // I don't think this is needed and never true
    //Ex 2) 12000 counts per wheel turn, so 2pi/12000 rad per count
    return (raw*(TWOPI/12000));
}


//Ex 3) from Lab 3. Command -10 to 10 -> 0 to 100% duty. EPWM2A = right motor
void setEPWM2A(float controleffort) {
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPA.bit.CMPA = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
}
//Ex 3) same for the left motor (EPWM2B)
void setEPWM2B(float controleffort) {
    controleffort = -controleffort; //flip sign so positive is forward on both motors
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPB.bit.CMPB = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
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
float Kct = 2.0;       //sweep: how hard it steers back onto the lane line when off it sideways; raise if lanes drift, lower if it snakes
int16_t rw_on = 0;    //right-wall re-zero: wall seen last tick
float rw_d = 0.0;      //filtered distright (mm)
float rw_s_start = 0.0;   //start of the bearing-fit window: distance along the lane there (m)
float rw_d_start = 0.0;   //start of the bearing-fit window: wall distance there (mm)
float rw_s_prev = 0.0;    //distance along the lane last tick (m)
float rw_err_sum = 0.0;   //sum of (odometry bearing error x distance driven) over the window
float rw_dist_sum = 0.0;  //distance driven over the window (m); rw_err_sum/rw_dist_sum = average bearing error

//keep a number inside a range (e.g. cap the turn command)
//Inputs: v, lo, hi
//Outputs: v limited to lo..hi
float clampf(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }
//keep an angle between -pi and pi so turns go the short way (e.g. -20 deg, not 340 deg)
//Inputs: angle a (rad)
//Outputs: same angle in -pi..pi
float wrapAngle(float a) { while (a > PI) a -= TWOPI; while (a < -PI) a += TWOPI; return a; }
//Wall re-zero: walls are at known spots (x or y = 0 or ARENA_SIZE), so a front/right sensor reading
//tells us exactly where we are and fixes odometry drift. But the sensor may be seeing the ball
//or a bad read, so only accept the measured value if it's within 0.5 m of odometry; else ignore it.
//Inputs: now = current x or y, meas = value from the wall sensor (m)
//Outputs: returns meas if within 0.5 m of now, else now (use: x = snapToWall(x, meas);)
float snapToWall(float now, float meas) { return (fabs(meas - now) < 0.5) ? meas : now; }

//fix x or y from a wall reading: the wall in direction a is d m from the robot center. Works out which
//wall that is (walls are at x or y = 0 or ARENA_SIZE) and sets that coordinate through snapToWall
//Inputs: direction the sensor faces a (rad), wall to robot center d (m)
//Outputs: x or y
void fixFromWall(float a, float d) { //shared by rezeroFrontWall and rezeroRightWall
    if (cos(a) > 0.7) x = snapToWall(x, ARENA_SIZE - d);       //facing +x: far x wall
    else if (cos(a) < -0.7) x = snapToWall(x, d);              //facing -x: x = 0 wall
    else if (sin(a) > 0.7) y = snapToWall(y, ARENA_SIZE - d);  //facing +y: far y wall
    else y = snapToWall(y, d);                                 //facing -y: y = 0 wall
}

//stop the robot for this tick (motion functions call it when they finish or get blocked)
//Inputs: none
//Outputs: Vref = turn = 0
void stopRobot(void) { Vref = 0.0; turn = 0.0; }

//start pose (first tick): robot center at (x_start, y_start) facing +x
//Inputs: none (uses x_start, y_start)
//Outputs: x, y, bearing_offset
void resetPose(void) {
    x = x_start;
    y = y_start;
    bearing_offset = -(Rwh/Wr)*(RightWheel - LeftWheel);
}

//call first every SWI tick, before the states
//Inputs: none (uses fromPYvalues)
//Outputs: Vref, turn (start pose on tick 0)
void motionTick(void) {
    if (numSWIcalls == 0) resetPose();
    Vref = fromPYvalues[0]; //start each tick from the Vref/turn Python sent (Lab 6 Ex 6), 0 if it sent nothing,
    turn = fromPYvalues[1]; //so Python can still drive the robot; a state/motion fn overwrites them when it runs
}

//LLA: every tick: if the camera sent a new ball or hole packet, save its largest blob ([0] area, [1] column, [2] row)
//LLA: and count packets in a row with and without it. If no packet comes for cam_timeout ticks, mark that color
//LLA: not seen. When a color is missing, col/row keep the last place it was seen. No turn/locate math here
//Inputs: none (uses NewCAMDataThreshold1/2 and fromCAMvaluesThreshold1/2 from the SerialB interrupt)
//Outputs: ball_area/col/row/count/miss/seen/age and the same for hole; clears NewCAMDataThreshold1/2
void readCamera(void) {
    //LLA: ball (Threshold1, ** header)
    if (NewCAMDataThreshold1 == 1) { //new ball packet
        NewCAMDataThreshold1 = 0;
        ball_age = 0;
        ball_area = fromCAMvaluesThreshold1[0]; //area of the largest blob, 0 = ball not in this frame
        if (ball_area > 0.0) { //ball in this packet
            ball_col = fromCAMvaluesThreshold1[1]; //column of its center
            ball_row = fromCAMvaluesThreshold1[2]; //row of its center
            if (ball_count < 1000) ball_count++; //one more packet in a row with it (capped so it can't overflow)
            ball_miss = 0;
            if (ball_count >= cam_frames) ball_seen = 1; //seen enough packets in a row: found
        } else { //not in this packet
            ball_count = 0;
            if (ball_miss < 1000) ball_miss++;
            if (ball_miss >= cam_frames) ball_seen = 0; //missed enough in a row: lost
        }
    } else if (ball_age < cam_timeout) {
        ball_age++; //no packet this tick, count how long
    } else { //no packet for 200 ms: don't trust old data
        ball_area = 0.0; ball_count = 0; ball_seen = 0;
    }

    //LLA: hole (Threshold2, *! header), same steps as the ball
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
        hole_area = 0.0; hole_count = 0; hole_seen = 0;
    }
}

//hold a heading: P on bearing error into turn. Pivots in place if > ~30 deg off.
//Inputs: heading (rad), speed (m/s)
//Outputs: Vref, turn
void driveHeading(float heading, float speed) {
    float e = wrapAngle(heading - bearing);
    Vref = (fabs(e) > 0.5) ? 0.0 : speed;
    turn = clampf(Kh*e, -turn_max, turn_max);
}

//pivot in place to a heading. DONE after 100 ms within 3 deg.
//Inputs: heading (rad)
//Outputs: Vref, turn; returns RUNNING / DONE
int16_t turnTo(float heading) {
    driveHeading(heading, 0.0);
    if (fabs(wrapAngle(heading - bearing)) < 0.05) settle_count++; else settle_count = 0; //count ticks within 0.05 rad (~3 deg); reset if it drifts out
    if (settle_count >= 25) { settle_count = 0; stopRobot(); return MOTION_DONE; } //held 25 ticks x 4 ms = 100 ms: done
    return MOTION_RUNNING;
}

//drive a heading until the front wall is stop_mm away; slows over the last 300 mm. DONE there.
//Inputs: heading (rad), speed (m/s), stop_mm
//Outputs: Vref, turn; returns RUNNING / DONE
int16_t driveToWall(float heading, float speed, float stop_mm) {
    float v = speed;
    if (distfront > 1.0 && distfront < 1400.0) { //valid (0 = no CAN read yet, 1400 = error)
        if (distfront < stop_mm) { stopRobot(); return MOTION_DONE; } //stop when close enough to the wall
        v = speed*clampf((distfront - stop_mm)/300.0, 0.3, 1.0); //slow down over the last 300 mm but never below 30% speed
    }
    driveHeading(heading, v);
    return MOTION_RUNNING;
}

//drive a heading until certain distance is reached 
//Inputs: heading (rad), speed (m/s), stop_mm
//Outputs: Vref, turn; returns RUNNING / DONE
int16_t driveUntil(float heading, float speed, float stop_mm) {
    
    float v = speed;
    LeftWheel = readEncLeft();
    RightWheel = readEncRight();
    LW_dist = LeftWheel/LW_RadperMeter;
    RW_dist = RightWheel/RW_RadperMeter;

    if ((LW_dist + RW_dist)/2 < stop_mm) { 
        driveHeading(heading, v);
        
    } else {
        stopRobot(); 
        return MOTION_DONE;
    }
    
    return MOTION_RUNNING;
}

//how far (m) the wall is in direction a, using the robot's x, y from the wheel encoders (not the sensors)
//Inputs: direction a (rad)
//Outputs: distance to that wall (m)
float distToWallAhead(float a) {
    if (cos(a) > 0.7) return ARENA_SIZE - x;  //facing +x: far x wall
    if (cos(a) < -0.7) return x;              //facing -x: the x = 0 wall
    if (sin(a) > 0.7) return ARENA_SIZE - y;  //facing +y: far y wall
    return y;                                 //facing -y: the y = 0 wall
}

//U-turn + lane shift, keeping the end wall on the robot's right so the right sensor re-zeros x and
//bearing at every wall: pivot CCW 90, drive lane_w (forward if the next lane is left of lane_heading,
//in reverse if right), pivot CCW 90 more. DONE facing back down the new lane.
//BLOCKED if odometry says less than half a lane of room is left (area covered).
//Inputs: lane_heading (rad), left (1/0), lane_w (m)
//Outputs: Vref, turn; returns RUNNING / DONE / BLOCKED
int16_t uTurn(float lane_heading, int16_t left, float lane_w) {
    float h = lane_heading + HALFPI; //heading during the shift
    float dx, dy;
    //uTurn() runs once per 4 ms tick and can't wait inside (that would freeze the robot), so uturn_phase
    //remembers which step we're on between calls, like curr_state for the main states:
    //0 = turn 90 deg, 1 = slide over one lane, 2 = turn 90 deg more. Returns RUNNING until step 2 finishes.
    switch (uturn_phase) {
    case 0: //first turn: pivot to face sideways (h). When lined up, save where the slide starts,
            //work out how far to slide (one lane, staying 0.25 m off the side wall), then go to step 1.
            //BLOCKED if less than half a lane of room is left = the whole arena is covered.
        if (turnTo(h) == MOTION_DONE) {
            uturn_x = x; uturn_y = y; rw_on = 0;
            uturn_len = clampf(distToWallAhead(left ? h : h + PI) - 0.25, 0.0, lane_w); //stay 0.25 m off the side wall
            if (uturn_len < 0.5*lane_w) return MOTION_BLOCKED;
            uturn_phase = 1;
        }
        break;
    case 1: //slide over one lane at half speed (forward if the next lane is to the left, reverse if right),
            //fixing position/bearing from the right wall on the way. Stop and go to step 2 once we've moved
            //uturn_len from the start point, or if the front wall gets closer than wall_stop_mm.
        rezeroRightWall(h, clampf(0.8*uturn_len, 0.1, 0.25)); //short last shift -> shorter fit
        dx = x - uturn_x;
        dy = y - uturn_y;
        //stop sliding if EITHER:
        //- moved uturn_len from the start: sqrt(dx^2 + dy^2) >= uturn_len
        //- OR, only when sliding forward: the front wall is closer than wall_stop_mm (backup in case
        //  odometry is off).
        //  distfront > 1.0 ignores 0 / glitch readings.
        if (dx*dx + dy*dy >= uturn_len*uturn_len || (left && distfront > 1.0 && distfront < wall_stop_mm)) {
            stopRobot();
            uturn_phase = 2; //next tick starts the second 90 deg turn
        } else {
            driveHeading(h, (left ? 0.5 : -0.5)*drive_speed);
        }
        break;
    default: //step 2, second turn: pivot to face back down the new lane (opposite the old lane).
             //When lined up, reset to step 0 for the next U-turn and return DONE.
        if (turnTo(lane_heading + PI) == MOTION_DONE) { uturn_phase = 0; return MOTION_DONE; }
        break;
    }
    return MOTION_RUNNING;
}

//go to (xg, yg): pivot toward it, then drive and steer, slowing near it. DONE within goal_tol.
//BLOCKED if the front wall gets within 100 mm. Doesn't avoid the ball yet.
//Inputs: goal xg, yg (m), speed (m/s)
//Outputs: Vref, turn; returns RUNNING / DONE / BLOCKED
int16_t goToPoint(float xg, float yg, float speed) {
    float dx = xg - x;
    float dy = yg - y;
    float d = sqrt(dx*dx + dy*dy);
    if (d < goal_tol) { stopRobot(); return MOTION_DONE; }
    if (distfront > 1.0 && distfront < 100.0) { stopRobot(); return MOTION_BLOCKED; }
    driveHeading(atan2(dy, dx), clampf(0.8*d + 0.05, 0.0, speed));
    return MOTION_RUNNING;
}

//Simi: here's a setup point you can use with goToPoint or change, let me know if you like this -Lucas
//setup point: the math for where the robot should stand to push the ball into the hole.
//Picture a straight line from the hole through the ball; the setup point is on that line, 'back' m past the ball.
//Inputs: none (uses ball_x, ball_y, hole_x, hole_y; back is set inside)
//Outputs: setup_x, setup_y (spot), setup_h (heading); returns 1 fits / 0 too close to a wall
float setupPoint() {
    float back = 0.2286;                        //9in -> m
    float dx = ball_x - hole_x;                 //step from the hole to the ball (x)
    float dy = ball_y - hole_y;                 //step from the hole to the ball (y)
    float d = sqrt(dx*dx + dy*dy);      //hole to ball distance
    if (d < 0.01) d = 0.01;             //ball on the hole: avoid dividing by 0
    setup_x = ball_x + back*dx/d;              //from the ball, go 'back' m further in the hole->ball direction
    setup_y = ball_y + back*dy/d;              //(dx/d, dy/d is that direction with length 1)
    setup_h = atan2(-dy, -dx);              //heading pointing from the ball back toward the hole
    //return (setup_x > 0.25 && setup_x < ARENA_SIZE - 0.25 && setup_y > 0.25 && setup_y < ARENA_SIZE - 0.25); //1 = fits, 0 = too close to a wall
    return d; //hole to ball distance
}

//front-wall re-zero: robot is stopped facing a wall. The wall is at a known spot, so the front sensor
//distance tells us exactly how far the robot is from it, which fixes x (facing an x wall) or y (facing a y wall)
//Inputs: heading (rad)
//Outputs: x or y (from distfront)
void rezeroFrontWall(float heading) {
    float d;
    if (distfront < 1.0 || distfront >= 1400.0) return; //no valid reading
    d = distfront*0.001 + front_sensor_offset;                 //wall to robot center (m)
    fixFromWall(heading, d);                                   //fix x or y from the wall in front
}

//right-wall re-zero: while driving straight along a wall on the robot's right, use the right sensor to
//fix odometry drift. Two fixes:
//1. position: the wall is at a known spot, so (wall distance) tells us x or y exactly, every tick.
//2. heading: if the wall distance grows or shrinks as we drive, we're not parallel to it. Every 'win' m,
//   compare that real angle to the angle odometry thinks it is, and correct bearing by the difference.
//Inputs: heading (rad), win (m)
//Outputs: x or y, bearing_offset (from distright)
void rezeroRightWall(float heading, float win) {
    float r = heading - HALFPI;                    //direction the right sensor faces (90 deg right of heading)
    float s = x*cos(heading) + y*sin(heading);     //how far along the lane we are (m)
    float d, corr;
    //skip (and restart) if: no wall in range (0-500 mm), robot is turning (> ~6 deg off heading),
    //or the reading jumped > 50 mm (ball, gap, corner)
    if (distright < 1.0 || distright > 500.0 || fabs(wrapAngle(heading - bearing)) > 0.1
        || (rw_on && fabs(distright - rw_d) > 50.0)) { rw_on = 0; return; }
    if (rw_on == 0) {                              //first good tick: start tracking from here
        rw_on = 1;
        rw_d = distright; rw_d_start = distright; rw_s_start = s; rw_s_prev = s; rw_err_sum = 0.0; rw_dist_sum = 0.0;
        return;
    }
    rw_d += 0.1*(distright - rw_d);                //smooth the reading (low-pass, ~40 ms)
    rw_err_sum += wrapAngle(bearing - heading)*fabs(s - rw_s_prev); //add up odometry's heading error x distance driven
    rw_dist_sum += fabs(s - rw_s_prev);                      //total distance driven in this window
    rw_s_prev = s;
    //fix 1, position: wall distance + sensor offset = how far the robot center is from the wall
    d = rw_d*0.001 + right_sensor_offset;          //mm -> m, wall to robot center
    fixFromWall(r, d);                                         //fix x or y from the wall on the right
    //fix 2, heading: once we've driven 'win' m
    if (fabs(s - rw_s_start) >= win && rw_dist_sum > 0.8*win) {
        //real angle to the wall = atan(change in wall distance / distance driven), minus
        //odometry's average angle over the same stretch = how wrong bearing is
        corr = atan((rw_d - rw_d_start)*0.001/(s - rw_s_start)) - rw_err_sum/rw_dist_sum;
        if (fabs(corr) < 0.25) bearing_offset += corr; //only small fixes (< ~14 deg); bigger = bad read, skip
        rw_s_start = s; rw_d_start = rw_d; rw_err_sum = 0.0; rw_dist_sum = 0.0; //start the next window
    }
}

//Grace: here's a sweep you can use or ignore, let me know if you like this -Lucas
//lawnmower sweep of the arena, one step per tick. Lanes go back and forth along x, each one lane_width further +y.
//Stop calling it to look at the ball, call it again to resume; sweepReset() starts over.
//Inputs: none
//Outputs: Vref, turn; returns RUNNING / DONE
int16_t sweepStep(void) {
    float h = (lane % 2 == 0) ? 0.0 : PI; //lane direction: even lanes face +x (0), odd lanes face -x (pi)
    float hc;                             //h plus a small correction to steer back onto the lane line
    int16_t r;                            //what uTurn returned
    //sweep_phase remembers the step between ticks: 0 drive lane, 1 stop at wall, 2 U-turn, 3 done
    switch (sweep_phase) {
    case 0: //drive the lane to the far wall
        rezeroRightWall(h, 0.25);                             //fix position from the side wall if there is one
        hc = h - clampf(Kct*(y - lane_y)*cos(h), -0.3, 0.3);  //steer back if drifted off the lane line
        if (driveToWall(hc, drive_speed, wall_stop_mm) == MOTION_DONE) { wall_wait = 0; sweep_phase = 1; } //at the wall: go to 1
        break;
    case 1: //stopped at the wall
        stopRobot();
        if (++wall_wait >= 25) { rezeroFrontWall(h); rw_on = 0; sweep_phase = 2; } //after 100 ms: fix x from the wall, go to 2
        break;
    case 2: //U-turn into the next lane
        r = uTurn(h, (lane % 2 == 0), lane_width);            //even lanes turn left, odd lanes turn right
        if (r == MOTION_DONE) { lane++; lane_y = y; sweep_phase = 0; } //done: next lane, back to 0
        else if (r == MOTION_BLOCKED) sweep_phase = 3;        //no room for another lane: go to 3
        break;
    default: //3: arena covered
        stopRobot();
        return MOTION_DONE;
    }
    return MOTION_RUNNING;                                    //not done yet, call again next tick
}

//start the lawnmower sweep over from the first lane
//Inputs: none
//Outputs: sweep back to lane 0
void sweepReset(void) {
    sweep_phase = 0; lane = 0; uturn_phase = 0; settle_count = 0; wall_wait = 0; rw_on = 0;
    lane_y = y; //lane 0 holds the start y (keeps it off the first wall)
}

 //END motion functions =================================================================
