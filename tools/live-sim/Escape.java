package frc.robot.kitbot;

import java.util.List;
import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.PlannerBackend.Obstacle;
import static frc.robot.kitbot.LiveSim.*;

/** First-leg contingency checks. All motion comes from delivered observations. */
final class Escape {
    static final int DIRECTIONS=8;
    static final double A=model.maxAcceleration();
    record Check(int exits,double extraSeconds,Vec2 brake,Vec2 exit,boolean veto){}
    static final Check OFF=new Check(-1,0,null,null,false);
    final boolean preflight,selective,walls;
    int screened,rejected,reranked,wallApproaches,interruptions;
    Check selected=OFF;
    Escape(boolean preflight,boolean selective,boolean walls){
        this.preflight=preflight;this.selective=selective;this.walls=walls;
    }

    // Sample a physically reachable coast to rest and eight possible paths out.
    // Use relative swept distance on each interval so crossing between samples counts.
    static boolean open(Traffic tracks,Vec2 a,Vec2 b,double t0,double t1){
        for(int i=0;i<tracks.size();i++)
            if(Traffic.segmentDistance(a.subtract(tracks.at(i,t0)),b.subtract(tracks.at(i,t1)))<Traffic.RESERVE+tracks.padding(i))
                return false;
        return true;
    }
    static Check probe(LiveSim s,List<Obstacle> map,Vec2 at,Vec2 v,double when,double gap){
        double stop=v.norm()/A;
        var end=at.add(v.scale(stop*.5));
        var arena=s.arena(map);
        boolean ok=FuelPlanner.clear(arena,at,end,map,1);
        int parts=Math.max(1,(int)Math.ceil(stop/.1));
        var p=at;
        for(int j=1;j<=parts&&ok;j++){
            double f=(double)j/parts;
            var next=at.add(v.scale(stop*f*(1-.5*f)));
            ok=open(s.traffic,p,next,when+stop*(j-1)/parts,when+stop*f);
            p=next;
        }
        int valid=0;
        Vec2 best=null;
        double space=-1;
        if(ok)for(int k=0;k<DIRECTIONS;k++){
            var delta=FuelPlanner.unit(k*Math.PI/4).scale(A*.30*.30);
            var exit=end.add(delta);
            if(!FuelPlanner.clear(arena,end,exit,map,1))continue;
            p=end;
            boolean safe=true;
            for(int j=1;j<=6;j++){
                double f=j/6.;
                var q=end.add(delta.scale(f<.5?2*f*f:1-2*(1-f)*(1-f)));
                if(!open(s.traffic,p,q,when+stop+.10*(j-1),when+stop+.10*j)){safe=false;break;}
                p=q;
            }
            if(!safe)continue;
            valid++;
            double room=Double.POSITIVE_INFINITY;
            for(int i=0;i<s.traffic.size();i++)room=Math.min(room,s.traffic.at(i,when+stop+.6).subtract(exit).norm());
            if(room>space){space=room;best=exit;}
        }
        double lead=when-s.elapsed;
        double proximity=Math.max(0,1-gap/1.25);
        double cost=(valid==0?1.65:valid<3?.55:valid<5?.19:0)+proximity*.58;
        // A long-range estimate influences the ranking only. Defer a near
        // pinch with neither a checked stop-and-exit nor meaningful separation.
        boolean veto=valid==0&&gap<.42&&lead<=.76;
        return new Check(valid,cost/(1+lead*.5),end,best,veto);
    }
    Check assess(LiveSim s,List<Obstacle> map,Rollout.Leg leg){
        if(!preflight)return OFF;
        screened++;
        Check worst=OFF;
        // Route samples include any waiting time. Never look up the hidden paths.
        int n=Math.max(1,(int)Math.ceil(leg.seconds()/.24));
        for(int j=0;j<=n;j++){
            double dt=leg.seconds()*j/n;
            var m=leg.route().sample(Math.max(0,dt-leg.forecast().delay));
            var p=point(m.x(),m.y());
            double when=s.elapsed+dt, gap=100;
            for(int i=0;i<s.traffic.size();i++)gap=Math.min(gap,p.subtract(s.traffic.at(i,when)).norm()-Traffic.CONTACT-s.traffic.padding(i));
            if(gap>1.6&&j!=n)continue;
            var c=probe(s,map,p,point(m.vxMps(),m.vyMps()),when,gap);
            if(c.veto){rejected++;return c;}
            if(worst==OFF||c.extraSeconds>worst.extraSeconds)worst=c;
        }
        return worst;
    }

    // At the wall a centered approach may put the robot inside planner
    // padding. Bring the edge of the roller to the ball with a chassis yaw.
    boolean edge(LiveSim s,FuelPlanner.Target target,List<Obstacle> map,long start){
        var b=target.center();
        double nearest=Math.min(Math.min(b.x(),W-b.x()),Math.min(b.y(),H-b.y()));
        double pad=s.arena(map).margin()+.043;
        var n=nearest==b.x()?point(-1,0):nearest==W-b.x()?point(1,0):nearest==b.y()?point(0,-1):point(0,1);
        // The planner represents posts with conservative square envelopes.
        for(var post:map){
            var d=post.centerM().subtract(b);
            double radius=post.envelopeRadiusM();
            var delta=point(d.x()-Math.max(-radius,Math.min(radius,d.x())),
                            d.y()-Math.max(-radius,Math.min(radius,d.y())));
            if(delta.norm()<nearest){
                nearest=delta.norm();
                if(nearest<1e-6)return false;
                n=delta.scale(1/nearest);
            }
        }
        if(nearest>pad-s.standoff()+.075)return false;
        double r=Math.max(s.standoff()+.015,pad-nearest);
        double reach=s.standoff()+.074;
        double side=Math.sqrt(Math.max(0,r*r-reach*reach));
        if(side>=Roller.WIDTH-.004)return false;
        var goal=b.subtract(n.scale(r));
        if(!Stress.canResumeAt(s,goal)||!FuelPlanner.visible(goal,target,map))return false;
        double tilt=Math.asin(side/r);
        double sign=Roller.dot(s.pose().position().subtract(goal),point(-n.y(),n.x()))>0?1:-1;
        var trial=s.direct(new org.frcworldstate.core.Geometry.Pose2(goal,FuelPlanner.heading(n)+sign*tilt),map,start);
        if(trial==null)return false;
        s.goal=goal;s.route=trial;s.chosen=(int)target.id();s.patch=1;wallApproaches++;
        return true;
    }

    // Reserve steering room beyond the end of the braking path. This penalty
    // breaks close ties in favor of exiting into the field instead of a corner.
    static double pocket(Vec2 p,List<Obstacle> map){
        double room=Math.min(Math.min(p.x(),W-p.x()),Math.min(p.y(),H-p.y()));
        for(var b:map){
            var d=b.centerM().subtract(p);
            double r=b.envelopeRadiusM();
            room=Math.min(room,Math.hypot(Math.max(0,Math.abs(d.x())-r),Math.max(0,Math.abs(d.y())-r)));
        }
        return Math.max(0,1.23-room)*.29;
    }

    // Discount a wide far-horizon buffer if the track is moving away or
    // stopped. Always retain the route planner's reserve, even for a pass.
    static double reserve(Roaming.Estimate est,int i,double now,double dt,Vec2 p){
        double margin=est.margin(i,now+dt);
        if(est.age(i,now)>.18||dt<.32)return margin;
        var q=est.at(i,now);
        var vel=est.at(i,now+.10).subtract(q).scale(10);
        var d=p.subtract(q);
        double closing=Roller.dot(d,vel)/Math.max(.01,d.norm());
        double approaching=Math.min(1,Math.max(0,(closing+.45)/.7));
        if(vel.norm()>1.2)return margin;
        return Math.min(margin,.32+.19*Math.min(1,vel.norm())+.47*approaching+.11*Math.min(1,dt));
    }
}
