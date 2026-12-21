package frc.robot.kitbot;

import java.util.*;
import static frc.robot.kitbot.LiveSim.*;
import static frc.robot.kitbot.StressTest.require;

/** Free-field regression checks. No device or motor interfaces. */
final class FreeTest {
    static void run()throws Exception{
        var net=PickupNet.bundled();
        var a=new LiveSim();a.roaming(21000,true,net);
        var b=new LiveSim();b.roaming(21000,false,net);
        require(a.intake.balls.equals(b.intake.balls)&&a.stress.roller.velocity.equals(b.stress.roller.velocity),"different starts");
        double dx=0,dy=0;
        for(int k=0;k<3000;k++)for(int i=0;i<2;i++){
            var p=a.actual().at(i,k*DT);
            require(p.equals(b.actual().at(i,k*DT)),"opponent divergence");
            require(p.subtract(a.actual().at(1-i,k*DT)).norm()>=Traffic.CONTACT-1e-6,"opponent overlap");
            for(var o:a.map())require(p.subtract(o.centerM()).norm()>=Roaming.R+o.radiusM()-1e-6,"post overlap");
            var delta=p.subtract(a.actual().at(i,0));
            dx=Math.max(dx,Math.abs(delta.x()));dy=Math.max(dy,Math.abs(delta.y()));
        }
        require(dx>2&&dy>2&&!a.traffic.lanes(),"motion stuck on a lane");
        try{a.actual().schedule(null,0,false);throw new AssertionError("truth accessible");}
        catch(IllegalStateException ok){}
        var sensor=new Observations(5,true,true);
        for(int k=0;k<=15;k+=3){
            double t=k*DT;
            sensor.queue.add(new Observations.Frame(k,Map.of(1,point(2+2*t-1.1*t*t,2)),
                new double[]{3,4},new double[]{6+t,9},null));
            sensor.deliver(k+3);
        }
        var m=sensor.memory.get(1);
        double speed=m.speedAt(.36).norm();
        require(Math.abs(speed-1.208)<.04&&m.at(.6).x()>m.at(.36).x(),"bad roll");
        require(m.at(3).equals(m.at(4))&&m.speedAt(3).norm()==0,"reversed after stopping");
        require(m.radius(.65)>m.radius(.36),"no uncertainty growth");
        sensor.deliver(29);
        require(sensor.tracks.balls.get(1).equals(m.at(.58)),"lost prediction");
        sensor.deliver(58);
        require(sensor.memory.isEmpty()&&sensor.tracks.balls.isEmpty(),"expired ghost");
        var first=new BallMemory();
        for(int k=0;k<8;k++)first.accept(k*.06,point(1+.008*(k%2),3));
        require(first.speedAt(.5).norm()==0,"jitter became velocity");
        first.accept(.48,point(2,3));
        require(first.fit.count()==1,"impulse retained old slope");
        a.stress.sensor.confirm(1);
        require(!a.stress.sensor.memory.containsKey(1),"ghost in memory");
        var field=new Pickup();var roller=new Roller();
        roller.opponents=new Traffic(0,true){
            @Override int size(){return 1;}
            @Override org.frcworldstate.core.Geometry.Vec2 at(int i,double t){return point(5+2*t,4);}
        };
        field.add(point(5.5,4));
        roller.step(field,a.pose(),a.pose(),List.of(),.02,sensor);
        require(roller.pushes>0&&roller.velocity.get(1).x()>1&&field.collected==0,"opponent did not push");
        // Erasing physical balls before planning must leave the selected action unchanged.
        a.roaming(21000,true,net);b.roaming(21000,true,net);
        b.intake.balls.clear();b.stress.roller.velocity.clear();
        a.paused=b.paused=true;a.tick();b.tick();
        require(a.chosen>0&&a.chosen==b.chosen&&a.goal.equals(b.goal),"truth leaked into plan");
        System.out.println("Free-field motion, missed detections, uncertainty, opponent impact and isolation passed");
    }
}
