package frc.robot.kitbot;

import static frc.robot.kitbot.LiveSim.*;
import static frc.robot.kitbot.StressTest.require;
import java.util.*;
import org.frcworldstate.core.Geometry.Pose2;

/** Regression tests for V5 in the desktop-only physics world. */
final class EscapeTest {
    static void run()throws Exception{
        var net=PickupNet.bundled();
        var sim=new LiveSim();sim.fifth(21000,net,true,true,true);
        var other=new LiveSim();other.fifth(21000,net,true,true,true);
        other.intake.balls.clear();other.stress.roller.velocity.clear();
        sim.paused=other.paused=true;
        sim.tick();other.tick();
        require(sim.decision!=null&&sim.escape.screened>0&&sim.chosen==other.chosen
            &&sim.goal.equals(other.goal)&&sim.escape.selected.equals(other.escape.selected),"V5 hidden scene access");
        for(var f:sim.decision.futures()){
            require(!f.escape().veto()&&f.score()<=f.rawRate()+1e-12
                &&f.escape().exits()>=0&&f.escape().exits()<=8,"unchecked decision");
        }
        var est=new TurnEstimate();
        est.accept(0,point(9,2),0);est.accept(1,point(13,4),0);
        sim.traffic=est;
        var center=Escape.probe(sim,sim.map(),point(2,2),Roller.ZERO,0,3);
        var corner=Escape.probe(sim,sim.map(),point(.72,.72),Roller.ZERO,0,3);
        require(center.exits()==8&&corner.exits()<center.exits()
                &&corner.extraSeconds()>center.extraSeconds(),"no corner cost");
        var blocked=Escape.probe(sim,sim.map(),point(7.5,2),point(2,0),0,.35);
        require(blocked.veto()&&blocked.exits()==0,"no veto on occupied braking arc");
        var passing=new Traffic(0,true){
            @Override org.frcworldstate.core.Geometry.Vec2 at(int i,double t){return point(2,4*t);}
        };
        require(!Escape.open(passing,point(0,2),point(4,2),0,1),"crossing between samples");
        // The original 49 cm straight-on pose would violate the hard margin.
        for(var ball:List.of(point(1.6,Roller.R),point(W-Roller.R,3.5),point(1.6,H-Roller.R),point(Roller.R,3.5))){
            sim.fifth(21000,net,true,true,true);
            var target=new FuelPlanner.Target(1,ball,1,.025);
            require(sim.escape.edge(sim,target,sim.map(),System.nanoTime()),"wall path missing "+ball);
            var end=sim.route.sample(sim.route.duration());
            var dest=new Pose2(point(end.x(),end.y()),end.headingRadians());
            var local=dest.toRobot(ball);
            require(Stress.canResumeAt(sim,dest.position())&&local.x()<=Roller.MOUTH
                &&Math.abs(local.y())<Roller.WIDTH,"illegal roller pose");
            var intake=new Pickup();intake.add(ball);
            var roller=new Roller();
            for(int j=1;j<=10;j++)roller.step(intake,dest,dest,sim.map(),j*DT,sim.stress.sensor);
            require(intake.collected==1,"edge pose cannot ingest");
        }
        sim.fifth(21000,net,true,true,true);sim.x=1.6;sim.y=.69;
        sim.traffic=est;sim.stress.resume(sim);
        require(sim.stress.recovering(),"no recovery");
        sim.tick();
        var crossing=new TurnEstimate();
        crossing.accept(0,point(sim.x+1.25,sim.y),sim.elapsed);
        crossing.accept(1,point(13,5),sim.elapsed);
        sim.traffic=crossing;
        sim.stress.monitor(sim);
        require(!sim.stress.recovering()&&sim.escape.interruptions==1,"ignored live traffic in recovery");
        sim.fifth(21000,net,true,true,true);sim.x=1.6;sim.y=.69;
        sim.traffic=est;sim.stress.resume(sim);
        for(int j=0;j<24;j++)sim.tick();
        require(Stress.canResume(sim,sim.pose().position())&&sim.guardStops==0&&!sim.stress.recovering(),"wall recovery failed");
        System.out.println("V5 exit checks, four wall pickups, recovery interruption and isolation passed");
    }
}
