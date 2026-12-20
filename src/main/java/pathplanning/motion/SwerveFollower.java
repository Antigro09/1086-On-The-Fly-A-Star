package pathplanning.motion;

import pathplanning.motion.MotionPath.Sample;
import pathplanning.motion.SwerveModel.Gains;

/** Stateful field-frame feedforward plus position/continuous-heading PID.
 * Own one instance per follower. Reset on loss of tracking or a change of target.
 * Velocity error supplies the derivative so a replan cannot kick the derivative.
 */
public final class SwerveFollower {
    public record Command(double vx,double vy,double omega) {}
    private final SwerveModel m;
    private double ix,iy,it;
    private Command previous;
    public SwerveFollower(SwerveModel model) { m=model; }
    public void reset() { ix=iy=it=0; previous=null; }

    private static double clamp(double n,double max) { return Math.max(-max,Math.min(max,n)); }
    private static double integral(double prev,double error,double dt,double cap,Gains g) {
        return g.i()==0 ? 0 : clamp(prev+error*dt,.15*cap/g.i());
    }
    private static double output(Gains g,double ff,double posError,double integral,double measured) {
        return ff + g.p()*posError + g.i()*integral + g.d()*(ff-measured);
    }
    public Command calculate(Sample p, double x,double y,double yaw,double vx,double vy,double omega,double dt) {
        return calculate(p,p,x,y,yaw,vx,vy,omega,dt);
    }
    /** Feedback uses the state at the measurement time. Command feedforward
     * targets the end of this drive interval. Reserve most of a saturated
     * axis for the planned acceleration, especially entering a braking turn. */
    public Command calculate(Sample p, Sample next, double x,double y,double yaw,
                             double vx,double vy,double omega,double dt) {
        if (!(dt>0 && dt<=.10) || !Double.isFinite(x+y+yaw+vx+vy+omega))
            throw new IllegalArgumentException("Invalid follower observation");
        double ex=p.x()-x, ey=p.y()-y, et=p.headingRadians()-yaw;
        et=Math.atan2(Math.sin(et),Math.cos(et));
        Gains xy=m.translation(), turn=m.rotation();
        double nextX=integral(ix,ex,dt,m.maxSpeed(),xy), nextY=integral(iy,ey,dt,m.maxSpeed(),xy);
        double nextT=integral(it,et,dt,m.maxOmega(),turn);
        double dx=output(xy,p.vxMps(),ex,nextX,vx)-p.vxMps();
        double dy=output(xy,p.vyMps(),ey,nextY,vy)-p.vyMps();
        double accel=Math.hypot(next.vxMps()-p.vxMps(),next.vyMps()-p.vyMps())/dt;
        double headroom=Math.max(.05,1-accel/m.maxAcceleration());
        double correction=Math.min(headroom,Math.max(.05,2*m.maxAcceleration()*dt)/Math.max(1e-12,Math.hypot(dx,dy)));
        dx=next.vxMps()+dx*correction;
        dy=next.vyMps()+dy*correction;
        double w=output(turn,p.omegaRadPerSec(),et,nextT,omega)+next.omegaRadPerSec()-p.omegaRadPerSec();
        // Slew the requested twist. Re-seeding from a lagging measurement on
        // every tick attenuates acceleration by the plant response at each step.
        if (previous==null) previous=new Command(vx,vy,omega);
        Command bounded=bound(dx,dy,w,previous.vx,previous.vy,previous.omega,yaw,dt);
        previous=bounded;
        // Conditional integration prevents accumulating error against saturation.
        if (correction>=.999 && (dx-bounded.vx())*ex<=1e-10) ix=nextX;
        if (correction>=.999 && (dy-bounded.vy())*ey<=1e-10) iy=nextY;
        if ((w-bounded.omega())*et<=1e-10) it=nextT;
        return bounded;
    }

    /** Limit desired twist and independent axis slew, then scale the change in velocity
     * space. The convex per-module speed constraint holds along that entire line
     * when the measured twist is inside the envelope. Emergency holds bypass PID. */
    public Command bound(double dx,double dy,double w,double vx,double vy,double omega,double yaw,double dt) {
        double scale=Math.min(1,m.maxSpeed()/Math.max(1e-12,Math.hypot(dx,dy)));
        dx*=scale; dy*=scale; w=clamp(w,m.maxOmega());
        double maxWheel=0;
        for (int i=0;i<4;i++)
            maxWheel=Math.max(maxWheel,m.module(i,yaw,dx,dy,w,0,0,0).speed());
        double wheelScale=Math.min(1,.995*m.speedCap()/Math.max(1e-12,maxWheel));
        dx=dx*wheelScale-vx; dy=dy*wheelScale-vy; w=w*wheelScale-omega;
        double linear=Math.min(1,m.maxAcceleration()*dt/Math.max(1e-12,Math.hypot(dx,dy)));
        dx*=linear; dy*=linear; w=clamp(w,m.maxAlpha()*dt);
        double f=1;
        for (int i=0;i<4;i++) {
            var current=m.module(i,yaw,vx,vy,omega,0,0,0);
            var next=m.module(i,yaw,vx+dx,vy+dy,omega+w,dx/dt,dy/dt,w/dt);
            double cap=.995*m.speedCap();
            if (next.speed()>cap && current.speed()<=cap) {
                // Find where the linear twist update meets this module's speed disk.
                double ux=next.vx()-current.vx(), uy=next.vy()-current.vy();
                double a=ux*ux+uy*uy,b=current.vx()*ux+current.vy()*uy;
                double c=current.speed()*current.speed()-cap*cap;
                if (a>0) f=Math.min(f,Math.max(0,(-b+Math.sqrt(Math.max(0,b*b-a*c)))/a));
            }
            double wheel=Math.hypot(current.vx()+f*(next.vx()-current.vx()),
                    current.vy()+f*(next.vy()-current.vy()));
            double force=m.availableForce(Math.max(current.speed(),wheel));
            f=Math.min(f,force/Math.max(1e-12,next.force()));
        }
        return new Command(vx+f*dx,vy+f*dy,omega+f*w);
    }
}
