package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TouchRev34;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;
import com.pedropathing.geometry.Pose;

@Autonomous
@Configurable // Panels
public class SelimSeqTest extends OpMode {
    private TelemetryManager panelsTelemetry;
    public Follower follower;
    private int pathState;
    private Paths paths;

    // =========================
    // SUBSYSTEM & ACTION STATE
    // =========================
    private TouchRev34 touchRev;
    private TouchRev34.PedroAction currentAction = null;
    private TelemetryPacket packet = new TelemetryPacket(); // Used to pass telemetry from actions

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(42.7149917627677, 13.700164744645797, Math.toRadians(90)));

        paths = new Paths(follower);

        // Initialize your subsystem
        touchRev = new TouchRev34(hardwareMap);

        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void loop() {
        // 1. Update Pedro Pathing
        follower.update();

        // 2. Run Subsystem Background Tasks (PID & Passive Scanning) ALWAYS
        touchRev.updatePID().run(packet);

        // 3. Process Active Sequences (e.g., scanShot)
        if (currentAction != null) {
            boolean isRunning = currentAction.run(packet);
            if (!isRunning) {
                // The action returned false, meaning it is finished
                currentAction = null;
            }
        }

        // 4. Update autonomous state machine
        autonomousPathUpdate();

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.getPose().getX());
        panelsTelemetry.debug("Y", follower.getPose().getY());
        panelsTelemetry.debug("Heading", follower.getPose().getHeading());
        panelsTelemetry.update(telemetry);
    }

    public static class Paths {
        public PathChain Path1;

        public Paths(Follower follower) {
            Path1 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(42.227, 9.015),
                                    new Pose(66.675, 10.853)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(113))
                    .build();
        }
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                // Start the first path
                follower.followPath(paths.Path1);
                setPathState(1);
                break;

            case 1:
                // Wait for the robot to finish driving
                if (!follower.isBusy()) {
                    // Robot has arrived! Queue up the shooting sequence
                    currentAction = touchRev.scanShot();
                    setPathState(2);
                }
                break;

            case 2:
                // Wait for the shooting sequence to finish
                if (currentAction == null) {
                    // The action is done! Move on to the next path or action
                    // follower.followPath(paths.Path2);
                    setPathState(3);
                }
                break;

            case 3:
                // Idle state / End of Auto
                break;
        }
    }

    // Helper method to cleanly switch states
    private void setPathState(int newState) {
        pathState = newState;
    }
}