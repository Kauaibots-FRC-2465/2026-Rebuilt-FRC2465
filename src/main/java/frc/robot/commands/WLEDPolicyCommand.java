package frc.robot.commands;

import java.io.File;
import java.util.Objects;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.kauaibots.subsystems.wled.WLEDSubsystem;

public class WLEDPolicyCommand extends Command {
    private static final String RED_ALLIANCE_MARQUEE_PATH =
            Filesystem.getDeployDirectory().getAbsolutePath() + File.separator + "red.bmp";
    private static final String BLUE_ALLIANCE_MARQUEE_PATH =
            Filesystem.getDeployDirectory().getAbsolutePath() + File.separator + "blue.bmp";
    private static final String SPONSORS_MARQUEE_PATH =
            Filesystem.getDeployDirectory().getAbsolutePath() + File.separator + "sponsors.bmp";

    private final Command sponsorsCommand;
    private final Command redAllianceCommand;
    private final Command blueAllianceCommand;

    private Command activeCommand;

    public WLEDPolicyCommand(WLEDSubsystem wled) {
        Objects.requireNonNull(wled);
        this.sponsorsCommand = wled.showBitmapAsMarquee(SPONSORS_MARQUEE_PATH);
        this.redAllianceCommand = wled.showBitmapAsMarquee(RED_ALLIANCE_MARQUEE_PATH);
        this.blueAllianceCommand = wled.showBitmapAsMarquee(BLUE_ALLIANCE_MARQUEE_PATH);
    }

    @Override
    public void initialize() {
        activeCommand = null;
    }

    @Override
    public void execute() {
        Command nextCommand = getDesiredCommand();
        if (nextCommand == activeCommand) {
            return;
        }

        if (activeCommand != null) {
            activeCommand.cancel();
        }

        activeCommand = nextCommand;
        CommandScheduler.getInstance().schedule(activeCommand);
    }

    @Override
    public void end(boolean interrupted) {
        if (activeCommand != null) {
            activeCommand.cancel();
            activeCommand = null;
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public boolean runsWhenDisabled() {
        return true;
    }

    private Command getDesiredCommand() {
        if (DriverStation.isDisabled()) {
            return sponsorsCommand;
        }

        DriverStation.Alliance alliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue);
        return alliance == DriverStation.Alliance.Red ? redAllianceCommand : blueAllianceCommand;
    }
}
