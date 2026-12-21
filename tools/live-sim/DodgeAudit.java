package frc.robot.kitbot;

import static frc.robot.kitbot.LiveSim.*;

/** Offline counterfactual only. Never passed to planning or execution. */
final class DodgeAudit {
    int brakeSafe,starts;
    void step(LiveSim s){
        int before=s.stress.avoid.dodges;
        double now=s.elapsed;
        var p=s.pose().position();
        var v=point(s.vx,s.vy);
        s.tick();
        if(before==s.stress.avoid.dodges)return;
        starts++;
        var map=s.map();
        var arena=s.arena(map);
        // Replay only the alternative brake-and-hold, with independent
        // opponent motion, from the pose just before the first steering step.
        for(int i=0;i<54;i++){
            var u=Roaming.limit(v,Math.max(0,v.norm()-model.maxAcceleration()*DT));
            var q=p.add(v.add(u).scale(.5*DT));
            if(!FuelPlanner.clear(arena,p,q,map,1)||s.actual().clearance(p,q,now+i*DT)<.19)return;
            v=u;p=q;
        }
        brakeSafe++;
    }
}
