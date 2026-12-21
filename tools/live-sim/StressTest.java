package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.*;
import static frc.robot.kitbot.LiveSim.point;

/** Run with --test, without NT, a robot, or the display. */
final class StressTest {
    static void require(boolean ok,String what){if(!ok)throw new AssertionError(what);}
    static void run()throws Exception{
        var a=new Crossings(1086);var b=new Crossings(1086);
        for(double t=0;t<60;t+=.02)require(a.at(1,t).equals(b.at(1,t)),"independent timeline");
        try{
            a.schedule(null,0,false);
            throw new AssertionError("planner could access future motion");
        }catch(IllegalStateException expected){}
        var field=new Pickup();field.add(point(2.5,2));
        var robot=new Pose2(point(2,2),0);
        var obs=new Observations(7);
        obs.queue.add(new Observations.Frame(0,Map.copyOf(field.balls),new double[]{1,2}));
        obs.deliver(2);require(obs.tracks.balls.isEmpty(),"future frame");
        obs.deliver(3);require(obs.tracks.balls.size()==1,"frame not delivered");
        obs.deliver(20);require(obs.tracks.balls.size()==1,"short dropout");
        obs.deliver(28);require(obs.tracks.balls.isEmpty(),"stale track");
        obs.queue.add(new Observations.Frame(30,Map.copyOf(field.balls),new double[]{1,2}));
        var roller=new Roller();
        roller.step(field,robot,robot,List.of(),.02,obs);
        require(field.collected==0,"instant pickup");
        for(int t=2;t<10;t++)roller.step(field,robot,robot,List.of(),t*.02,obs);
        obs.deliver(33);
        require(field.collected==1&&obs.tracks.balls.isEmpty(),"ghost after beam break");
        var side=new Pickup();side.add(point(2,2.475));
        roller=new Roller();
        roller.step(side,new Pose2(point(2,1.98),0),robot,List.of(),.02,obs);
        require(side.collected==0&&roller.rejected>0&&roller.velocity.get(1).y()>0,"side impact");
        var pair=new Pickup();pair.add(point(1,1));pair.add(point(1.14,1));
        roller.velocity.put(1,point(1,0));roller.velocity.put(2,point(0,0));roller.collide(pair,List.of());
        require(roller.velocity.get(2).x()>0&&Math.abs(roller.velocity.get(1).x()+roller.velocity.get(2).x()-1)<1e-9,
                "normal momentum");
        var net=PickupNet.bundled();
        require(net.inputs==12&&net.width==32,"unexpected model shape");
        var s=new LiveSim();s.challenge(5100,true,net);
        require(!Stress.canResume(s,point(1.6,.69))&&Stress.canResume(s,point(1.6,.74)),"wall restart margin");
        var nearPost=new LiveSim();nearPost.x=4.2;nearPost.y=2.65;
        require(!Stress.canResume(nearPost,point(4.69,2.72))&&Stress.canResume(nearPost,point(4.69,2.65)),"post restart margin");
        var stopped=new LiveSim();stopped.challenge(15050,true,net);
        stopped.x=4.69;stopped.y=2.72;
        stopped.stress.resume(stopped);
        require(stopped.stress.recovering(),"braking recovery");
        for(int i=0;i<24;i++){
            stopped.tick();
            require(stopped.guardStops==0&&Math.hypot(stopped.vx,stopped.vy)<.38,"retreat speed or clearance");
        }
        require(Stress.canResume(stopped,stopped.pose().position())&&stopped.dirty,"restart after braking");
        var observations=new LinkedHashMap<>(s.observed().balls);
        s.intake.balls.clear();s.paused=true;s.tick();
        require(s.decision!=null&&observations.equals(s.observed().balls)&&s.elapsed==0,"hidden truth used for plan");
        require(s.action.inputs.values().stream().allMatch(f->f.length==12),"missing features");
        var lost=new LiveSim();lost.challenge(5100,true,net);lost.observed().balls.clear();lost.paused=true;lost.tick();
        require(lost.route==null&&!lost.done,"blind drive or false completion");
        int brakes=0,misses=0,blackouts=0;
        for(int seed=5100;seed<5104;seed++){
            s.challenge(seed,true,net);
            for(int i=0;i<3000&&!s.done;i++){
                s.tick();
                require(s.intake.balls.size()+s.intake.collected==s.intake.serial,"piece conservation");
                require(s.intake.collected==s.stress.sensor.confirmed.size(),"double pickup");
                require(s.minGap>=.025,"guard bypass");
            }
            brakes+=s.stress.brakes;misses+=s.stress.sensor.missed;blackouts+=s.stress.sensor.lostFrames;
        }
        require(brakes>0&&misses>0&&blackouts>0,"missing perturbations");
        System.out.println("Stress tests passed including delayed tracks, intake, braking and guard checks");
    }
}
