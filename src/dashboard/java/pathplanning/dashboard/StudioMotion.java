package pathplanning.dashboard;

import static pathplanning.dashboard.JsonSupport.*;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import pathplanning.geometric.Geometry.Pose;
import pathplanning.geometric.Geometry.Rectangle;
import pathplanning.geometric.SweptCollision;
import pathplanning.motion.SwerveFollower;
import pathplanning.motion.SwerveModel;
import pathplanning.motion.SwerveTrajectory;

/** Only numeric, bounded motion configuration reaches the local solver.
 * No browser endpoint writes robot settings. All quantities are in SI. */
final class StudioMotion {
    private StudioMotion() {}
    private static SwerveModel.Gains gains(JsonNode n) {
        return new SwerveModel.Gains(number(n,"p",0,100),number(n,"i",0,100),number(n,"d",0,100));
    }
    static SwerveModel parse(JsonNode n) {
        return new SwerveModel(number(n,"maxSpeed",.1,10),number(n,"maxAcceleration",.1,30),
                number(n,"maxCentripetal",.1,30),number(n,"maxOmega",.05,30),number(n,"maxAlpha",.05,80),
                number(n,"mass",8,100),number(n,"inertia",.15,30),number(n,"wheelbase",.15,1.4),
                number(n,"track",.15,1.4),number(n,"wheelRadius",.02,.13),number(n,"driveRatio",1,20),
                number(n,"wheelSpeed",.2,12),number(n,"statorAmps",5,200),number(n,"voltage",6,14),
                number(n,"friction",.1,3),gains(required(n,"translation")),gains(required(n,"rotation")));
    }

    static ObjectNode encode(SwerveTrajectory t,StudioSelector.Field field) {
        var p=t.profile();
        var model=t.model();
        var motion=object().put("status","SUCCESS").put("geometry_kind","cubic_bezier").put("executable",false)
                .put("duration_s",p.durationSec()).put("length_m",t.curve().lengthM())
                .put("peak_speed_mps",p.peakSpeedMps()).put("continuity",t.continuity())
                .put("force_n",model.staticForce()).put("speed_cap",model.speedCap());
        // Derived constants keep instantaneous per-wheel display in sync with the Java motor model.
        motion.put("idle_amps",model.current(0)).put("amps_per_n",model.current(1)-model.current(0))
                .put("volts_per_mps",model.volts(1,0)-model.volts(0,0))
                .put("resistance",model.volts(0,0)/model.current(0));
        DashboardModel.encodeCurve(motion,t.curve(),p);
        if (p.durationSec()<=60) motion.set("feedback",feedback(t,field));
        return motion;
    }

    /** Deterministic PID test fixture. The initial error and first-order lag are
     * deliberately visible in Studio. This is never a robot measurement. */
    private static ObjectNode feedback(SwerveTrajectory t,StudioSelector.Field field) {
        final double dt=.020, lag=.060, offset=.05, yawOffset=Math.toRadians(3);
        var follower=new SwerveFollower(t.model());
        var boxes=field.obstacles().stream().map(o->{
            var p=o.centerM();double r=o.envelopeRadiusM();
            return new Rectangle(p.x()-r,p.y()-r,p.x()+r,p.y()+r);
        }).toList();
        double radius=field.footprint().boundingRadiusM()+field.clearance();
        boolean clear=true;
        var start=t.sample(0);
        double x=start.x(),y=start.y()+offset,yaw=start.headingRadians()+yawOffset;
        double vx=0,vy=0,omega=0,sum=0,angleSum=0,max=0;
        Pose prev=new Pose(x,y,yaw);
        double response=1-Math.exp(-dt/lag);
        int n=(int)Math.ceil(t.duration()/dt);
        var data=object().put("delay_s",lag).put("offset_m",offset).put("offset_rad",yawOffset);
        var poses=data.putArray("poses");
        int spacing=Math.max(1,(n+299)/300);
        for (int i=0;i<=n;i++) {
            double time=Math.min(t.duration(),i*dt);
            var p=t.sample(time);
            double e=Math.hypot(x-p.x(),y-p.y()), a=p.headingRadians()-yaw;
            a=Math.atan2(Math.sin(a),Math.cos(a));
            sum+=e*e; angleSum+=a*a; max=Math.max(max,e);
            var actual=new Pose(x,y,yaw);
            if (x<radius || y<radius || x+radius>field.bounds().maxXM()
                    || y+radius>field.bounds().maxYM()) clear=false;
            for (var box:boxes) if (SweptCollision.intersects(prev,actual,box,radius)) clear=false;
            prev=actual;
            if (i%spacing==0 || i==n) poses.addArray().add(time).add(x).add(y).add(yaw).add(e).add(a);
            if (i==n) break;
            var cmd=follower.calculate(p,t.sample(time+dt),x,y,yaw,vx,vy,omega,dt);
            vx+=response*(cmd.vx()-vx); vy+=response*(cmd.vy()-vy); omega+=response*(cmd.omega()-omega);
            double step=Math.min(dt,t.duration()-time);
            x+=vx*step; y+=vy*step; yaw+=omega*step;
        }
        var goal=t.sample(t.duration());
        return data.put("clears",clear).put("final_m",Math.hypot(x-goal.x(),y-goal.y())).put("rms_m",Math.sqrt(sum/(n+1))).put("max_m",max).put("rms_rad",Math.sqrt(angleSum/(n+1)));
    }
}
