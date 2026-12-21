package frc.robot.kitbot;

import java.util.*;
import static frc.robot.kitbot.LiveSim.*;
import static frc.robot.kitbot.StressTest.require;

/** Verify admission, temporal pairing, terminal guards and the two replay channels. */
final class ForecastTest {
    static void run()throws Exception{
        var net=PickupNet.bundled();
        var a=new LiveSim();a.experiment(21000,net,true,true);
        var b=new LiveSim();b.experiment(21000,net,true,true);
        b.intake.balls.clear();b.stress.roller.velocity.clear();
        a.paused=b.paused=true;a.tick();b.tick();
        require(a.chosen>0&&a.chosen==b.chosen&&a.goal.equals(b.goal),"V4 hidden ball access");
        var estimate=new TurnEstimate();
        estimate.accept(0,point(4,3),0);
        estimate.accept(0,point(4.1,3),.06);
        var forecast=estimate.at(0,.36);
        estimate.accept(0,point(7,2),.01);
        require(estimate.at(0,.36).equals(forecast),"retimed stale detection");
        estimate.accept(0,point(4,3),1);
        require(estimate.at(0,1.32).equals(point(4,3)),"stale turn");
        var ball=new BallMemory(true);
        for(int i=0;i<=5;i++)ball.accept(i*.06,point(4.54,3));
        ball.assess(.30,point(4,3),estimate,point(2,0));
        require(ball.at(.6).x()>4.7&&ball.fit.at(.6).x()==4.54,"contact hypothesis changed measured fit");
        ball.assess(.30,point(4,3),estimate,Roller.ZERO);
        require(ball.at(.6).x()==4.54,"contact survives contrary evidence");
        var race=new CompareView(25188,false,true,true,true);
        require(!race.old.stress.sensor.v4&&race.old.temporal()&&race.model.traffic instanceof TurnEstimate,
            "mislabelled V3 or V4");
        var readings=new HashMap<String,Double>();
        for(int k=1;k<=3000&&!race.ended();k++){
            race.advance();
            var s=race.model;
            require(s.minGap>=.025&&race.old.minGap>=.025,"unsafe accepted motion");
            require(s.intake.collected+s.intake.balls.size()==s.intake.serial,"lost piece");
            if(k<=16){
                race.readback.send(s,readings::put,(name,data)->{});
                require(readings.containsKey("V4TrafficErrorM")==(k==16),"misaligned traffic replay");
                require(readings.containsKey("V4ErrorM")==(k>=15),"misaligned ball replay");
                require(!readings.containsKey("V2ErrorM"),"wrong comparator");
            }
        }
        require(race.old.guardStops==1&&race.old.intake.collected==8&&race.model.intake.collected==19,
            "changed reference replay");
        race.reset(27051);
        while(!race.model.done&&!race.ended())race.advance();
        require(race.model.guardStops==1&&race.model.status.equals("Traffic guard")
            &&!race.model.moving()&&race.model.route==null,"V4 suppressed a terminal guard");
        System.out.println("V4 tracking, impact isolation, replay timing and both guard outcomes passed");
    }
}
