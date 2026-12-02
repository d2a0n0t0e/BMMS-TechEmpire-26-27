/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */


package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;


/*
 * This file includes a teleop (driver-controlled) file for the TechElement bot for the
 * 2026-2027 FIRST® Tech Challenge. It leverages a mecanum system for robot mobility,
 * one motor driving an intake roller, one motor driving a feeder roller, and two independent
 * high-speed launcher motors.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

@TeleOp(name = "BioBuzz TechElement Teleop", group = "TechElement")
//@Disabled
public class BioBuzzTechElementTeleop extends OpMode {

    // Declare OpMode members.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotorEx nectarShooterSwag = null;
    private DcMotorEx pollenShooterSwag = null;
    private DcMotor intakeBob = null;
    private DcMotor windowWasher = null;

    /*
     * These four variables are used to control the velocity of the launcher motors.
     * They are all in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only run the feeder motor when the launcher motor is spinning fast
     * enough to make a successful throw.
     */
    public final int POLLEN_LAUNCHER_TARGET_VELOCITY = 1250;
    public final int POLLEN_LAUNCHER_MIN_VELOCITY = 1200;
    public final int NECTAR_LAUNCHER_TARGET_VELOCITY = 1350;
    public final int NECTAR_LAUNCHER_MIN_VELOCITY = 1300;

    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double backLeftPower;
    double frontLeftPower;
    double backRightPower;
    double frontRightPower;

    // Create a variable to set to the intake.
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        nectarShooterSwag = hardwareMap.get(DcMotorEx.class, "nectar_shooter_swag");
        pollenShooterSwag = hardwareMap.get(DcMotorEx.class, "pollen_shooter_swag");
        intakeBob = hardwareMap.get(DcMotor.class,"intake_bob");
        windowWasher = hardwareMap.get(DcMotor.class, "window_washer");

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);

        /*
         * Intake and Feeder motor direction settings.
         */
        intakeBob.setDirection(DcMotor.Direction.FORWARD);
        windowWasher.setDirection(DcMotor.Direction.FORWARD);
        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        backRightDrive.setZeroPowerBehavior(BRAKE);
        frontLeftDrive.setZeroPowerBehavior(BRAKE);
        backLeftDrive.setZeroPowerBehavior(BRAKE);
        frontRightDrive.setZeroPowerBehavior(BRAKE);
        intakeBob.setZeroPowerBehavior(BRAKE);
        windowWasher.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launchers to the RUN_USING_ENCODER run mode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * to a number much higher than your set point, make sure that your encoders are plugged
         * into the port beside the motor. And that the motors polarity is consistent
         * through any wiring.
         */
        nectarShooterSwag.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooterSwag.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        nectarShooterSwag.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        pollenShooterSwag.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("1) Axial:    Driving forward and backward                Left-joystick Forward/Backward");
        telemetry.addLine("2) Lateral:  Strafing right and left                     Left-joystick Right and Left");
        telemetry.addLine("3) Yaw:      Rotating Clockwise and counter clockwise    Right-joystick Right and Left");
        telemetry.addLine("Hold left bumper to engage Nectar Launcher, will start feeder motor once ready");
        telemetry.addLine("Hold right bumper to engage Pollen Launcher, will start feeder motor once ready");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called mecanumDrive. The mecanumDrive function takes the input from
         * the joysticks, and applies power to the left and right, front and back, drive motors to move
         * the robot as requested by the driver. "mecanum" refers to the control style we're using here.
         * A mecanum drive is a four-wheel omnidirectional drivetrain that lets a robot or vehicle
         * move in any direction: forward, backward, sideways (strafing), or diagonally—while rotating
         * at the same time. Each wheel has angled rollers mounted at 45° to the wheel's axis,
         * turning motor spin into diagonal ground forces that combine or cancel out depending on wheel
         * direction.
         */
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        /*
         * Set the intakeBob power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * This gives us proportional control of the intake speed. The speed increases as we pull
         * the right trigger further. It's occasionally helpful to be able to reverse the intake,
         * so we also factor in the left trigger. If the left trigger is fully depressed,
         * the intakePower variable will be -1. If the right trigger is fully depressed, the variable
         * will be 1. If the driver pulls both triggers, the intake will remain off.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        /*
         * The pollenLaunch() function handles setting motor velocity, and running the window
         * washer motor to feed the elements into the launcher wheel.
         */
        pollenLaunch();

        /*
         * The nectarLaunch() function handles setting motor velocity, and running the window
         * washer motor to feed the elements into the launcher wheel.
         */
        nectarLaunch();

        /*
         * Here we set our intake motor's intake power. The order of operations
         * here is important though. The gamepad triggers define the starting point for the intake
         * power variable in each loop of our code, but inside our launch function we also sometimes
         * change the intake power. So we need to give our launch function a chance to modify the
         * variable before we write it to our motor and servos.
         */
        intakeBob.setPower(intakePower);

        // Show the elapsed game time and wheel power.
        telemetry.addData("Status", "Run Time: " + runtime.toString());
        telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
        telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
        telemetry.update();

    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
    }

    void mecanumDrive(double axial, double lateral, double yaw) {
        double max;
        // This calculates the power needed for each wheel based on the amount of axial,
        // strafe lateral, and yaw
        double frontLeftPower = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backRightPower = axial + lateral - yaw;
        double backLeftPower = axial - lateral + yaw;

        // Normalize the values so no wheel power exceeds 100%
        // This ensures that the robot maintains the desired motion.
        max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        // This is debug code:
        //
        // Uncomment the following code to test your motor directions.
        // Each button should make the corresponding motor run FORWARD.
        //   1) First get all the motors to take to correct positions on the robot
        //      by adjusting your Robot Configuration if necessary.
        //   2) Then make sure they run in the correct direction by modifying
        //      the setDirection() calls above.
        // Once the correct motors move in the correct direction re-comment this code.

            /*
            frontLeftPower  = gamepad1.x ? 1.0 : 0.0;  // X gamepad
            backLeftPower   = gamepad1.a ? 1.0 : 0.0;  // A gamepad
            frontRightPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad
            backRightPower  = gamepad1.b ? 1.0 : 0.0;  // B gamepad
            */
        // We multiply by speedLimit so that it can be set lower for outreaches
        // When a young child is driving the robot, we may not want to allow full
        // speed.
        double speedLimit = 1.0;
        // Send calculated power to wheels
        frontLeftDrive.setPower(speedLimit * frontLeftPower);
        frontRightDrive.setPower(speedLimit * frontRightPower);
        backLeftDrive.setPower(speedLimit * backLeftPower);
        backRightDrive.setPower(speedLimit * backRightPower);
    }

    void pollenLaunch() {
        /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our pollenLaunch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        if (gamepad1.right_bumper) {
            pollenShooterSwag.setVelocity(POLLEN_LAUNCHER_TARGET_VELOCITY);
        } else {
            pollenShooterSwag.setVelocity(0);
        }

        /*
         * Here we ask if the driver is currently pressing the right bumper, AND the pollen launcher is
         * spinning fast enough to make a successful shot. If it is, then we will turn on the
         * window washer motor to start feeding the elements into the pollen launcher motor. We also
         * add some power to the intake power. This can sometimes help dislodge stuck elements from
         * inside the hopper.
         */
        if (gamepad1.right_bumper && pollenShooterSwag.getVelocity() > POLLEN_LAUNCHER_MIN_VELOCITY) {
            windowWasher.setPower(1);
            intakePower += 0.5;
        } else {
            windowWasher.setPower(0);
        }
    }
    void nectarLaunch() {
        /*
         * Calling gamepad1.left_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the left gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        if (gamepad1.left_bumper) {
            nectarShooterSwag.setVelocity(NECTAR_LAUNCHER_TARGET_VELOCITY);
        } else {
            nectarShooterSwag.setVelocity(0);
        }

        /*
         * Here we ask if the driver is currently pressing the right bumper, AND the launcher is
         * spinning fast enough to make a successful shot. If it is, then we will turn on the
         * windmill servo to start feeding the elements into the launcher motor. We also
         * add some power to the intake power. This can sometimes help dislodge stuck elements from
         * inside the hopper.
         */
        if (gamepad1.left_bumper && nectarShooterSwag.getVelocity() > NECTAR_LAUNCHER_MIN_VELOCITY) {
            windowWasher.setPower(1);
            intakePower += 0.5;
        } else {
            windowWasher.setPower(0);
        }
    }

}