package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import edu.wpi.first.units.measure.AngularVelocity;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

public class Robot extends TimedRobot {
  private final TalonFX motorPop = new TalonFX(30);
  private final TalonFX motorRotation = new TalonFX(31);  

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.5).withSlot(0);//馬達速度控制
  private static final AngularVelocity kFreeSpeed = RPM.of(6000);//定義馬達轉速上限

  private final XboxController xbox = new XboxController(0);

  private int PopRPM = 1000;//定義彈出馬達轉速
  private int RotationRPM = 400;//定義旋轉馬達轉速
  private boolean isInverted = false;//定義馬達正反轉

  public Robot() {
    var motorPopconfig = motorPop.getConfigurator();
    var motorRotationconfig = motorRotation.getConfigurator();
  
    motorPop.getConfigurator().apply(new TalonFXConfiguration());

    motorPopconfig.apply(new FeedbackConfigs()
    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor));//用編碼器回授

    motorPopconfig.apply(new MotorOutputConfigs()
    .withInverted(InvertedValue.Clockwise_Positive)//馬達反轉(順時針為正)
    .withNeutralMode(NeutralModeValue.Coast));//馬達停止模式(滑行)

    motorPopconfig.apply(new CurrentLimitsConfigs()
    .withStatorCurrentLimit(Amps.of(120))//馬達線圈電流限制
    .withStatorCurrentLimitEnable(true)
    .withSupplyCurrentLimit(Amps.of(70))//供應電流限制
    .withSupplyCurrentLimitEnable(true));

    motorPopconfig.apply(
    new Slot0Configs().withKP(0.1)
                      .withKI(0)
                      .withKD(0)
                      .withKV(12.0/ kFreeSpeed.in(RotationsPerSecond))// 前饋增益
    );

    motorRotationconfig.apply(new FeedbackConfigs()
    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor));

    motorRotationconfig.apply(new MotorOutputConfigs()
    .withInverted(InvertedValue.Clockwise_Positive)
    .withNeutralMode(NeutralModeValue.Brake));

    motorRotationconfig.apply(new VoltageConfigs()
    .withPeakReverseVoltage(Volts.of(0)));

    motorRotationconfig.apply(new CurrentLimitsConfigs()
    .withStatorCurrentLimit(Amps.of(120))
    .withStatorCurrentLimitEnable(true)
    .withSupplyCurrentLimit(Amps.of(70))
    .withSupplyCurrentLimitEnable(true));

    motorRotationconfig.apply(
    new Slot0Configs().withKP(0.1)
                      .withKI(0)
                      .withKD(0)
                      .withKV(12.0/ kFreeSpeed.in(RotationsPerSecond))
    );
  }

  @Override
  public void robotPeriodic() {}

  @Override
  public void autonomousInit() {}

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {}

  @Override
  public void teleopPeriodic() {
    double targetPRPM = PopRPM;//定義Pop馬達目標轉速
    double actualPRPM = motorPop.getRotorVelocity().getValue().in(RPM);//取得Pop馬達真實轉速
    double targetRRPM = RotationRPM;//定義Rotation馬達目標轉速
    double actualRRPM = motorRotation.getRotorVelocity().getValue().in(RPM);//取得Rotation馬達真實轉速

    if(xbox.getLeftBumperButtonPressed()){
      isInverted = !isInverted;//切換正反轉狀態
      if(isInverted){
      motorPop.setControl(velocityRequest.withVelocity(RPM.of(targetPRPM)));//正轉
      }else{
      motorPop.setControl(velocityRequest.withVelocity(RPM.of(-targetPRPM)));//反轉
      }
    }else{
      motorPop.stopMotor();
    }

    if(xbox.getRightBumperButton()){//按下RightBumperButton，馬達持續旋轉直到放開
      motorRotation.setControl(velocityRequest.withVelocity(RPM.of(targetRRPM)));
    }else{
      motorRotation.stopMotor();
    }

    SmartDashboard.putNumber("actualPop", actualPRPM);//顯示馬達目標與真實轉速
    SmartDashboard.putNumber("targetPop", targetPRPM);
    SmartDashboard.putNumber("actualRotate", actualRRPM);
    SmartDashboard.putNumber("targetRotate", targetRRPM);
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void testInit() {}

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {}
}