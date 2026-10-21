import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Buzz_Auto", group = "Autonomous")
public class auto extends LinearOpMode {
    private DcMotor Intake;
    private DcMotor Shooter;
    private DcMotor Kicker;
    private Servo Release_Pollen;

    private DcMotor FrontLeft;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;


    public void runOpMode() {

        ////////////////////////////
        //////////Hardware/////////

        Intake = hardwareMap.get(
                DcMotorEx.class,
                "Intake");


        Shooter = hardwareMap.get(
                DcMotorEx.class,
                "Shooter");


        Kicker = hardwareMap.get(
                DcMotor.class,
                "Kicker");


        FrontLeft = hardwareMap.get(
                DcMotor.class,
                "FrontLeft");


        FrontRight = hardwareMap.get(
                DcMotor.class,
                "FrontRight");


        BackLeft = hardwareMap.get(
                DcMotor.class,
                "BackLeft");


        BackRight = hardwareMap.get(
                DcMotor.class,
                "BackRight");

        Release_Pollen = hardwareMap.get(
                Servo.class,
                "Release_Pollen");


    }




}
