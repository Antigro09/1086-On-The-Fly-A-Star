package pathplanning.motion;

import pathplanning.motion.MotionPath.Limits;
import pathplanning.motion.TimeParameterizer.Angular;
import pathplanning.motion.TimeParameterizer.Ramp;

/**
 * Symmetric four-module swerve, SI units. One Kraken X60 FOC per wheel.
 * Feedforward force distribution assumes uniform normal load, no tip/load transfer
 * and an ideal steer axis. Use measured values and leave reserve for disturbances.
 */
public record SwerveModel(double maxSpeed, double maxAcceleration, double maxCentripetal,
                          double maxOmega, double maxAlpha, double mass, double inertia,
                          double wheelbase, double track, double wheelRadius, double driveRatio,
                          double wheelSpeed, double statorAmps, double voltage, double friction,
                          Gains translation, Gains rotation) {
    // WPILib DCMotor.getKrakenX60Foc(1), nominal 12 V.
    static final double R = 12.0/483, KT = 9.37/483, FREE_AMPS = 2;
    static final double KV = 5800*Math.PI/30/(12-R*FREE_AMPS);
    public record Gains(double p, double i, double d) {
        public Gains {
            for (double g : new double[]{p,i,d})
                if (!(g>=0 && g<=100)) throw new IllegalArgumentException("PID gains must be in [0,100]");
        }
    }
    public SwerveModel {
        for (double v : new double[]{maxSpeed,maxAcceleration,maxCentripetal,maxOmega,maxAlpha,
                mass,inertia,wheelbase,track,wheelRadius,driveRatio,wheelSpeed,statorAmps,voltage,friction})
            if (!Double.isFinite(v) || v < 1e-4 || v > 1000)
                throw new IllegalArgumentException("Invalid swerve limits");
        if (translation==null || rotation==null || voltage<=R*FREE_AMPS || statorAmps<=FREE_AMPS)
            throw new IllegalArgumentException("Invalid drive or controller configuration");
    }
    public static SwerveModel rebuilt() {
        return new SwerveModel(4.75,4.2,4.2,Math.toRadians(540),Math.toRadians(720),
                52.1631,4.088,.59055,.59055,.0444754,4.66666666666667,5.79,75,12,1.2,
                new Gains(4.75,0,0),new Gains(6,0,1));
    }
    public static SwerveModel practice() {
        // The stripped drive still needs measurement. Retain the full-robot mass estimate
        // and use commissioning caps independently of any Studio settings.
        SwerveModel r=rebuilt();
        return new SwerveModel(.35,.65,.65,.65,1.6,r.mass,r.inertia,r.wheelbase,r.track,
                r.wheelRadius,r.driveRatio,r.wheelSpeed,r.statorAmps,r.voltage,r.friction,
                new Gains(2.5,0,0),new Gains(2.5,0,0));
    }
    public SwerveModel withGains(Gains xy,Gains yaw) {
        return new SwerveModel(maxSpeed,maxAcceleration,maxCentripetal,maxOmega,maxAlpha,mass,inertia,
                wheelbase,track,wheelRadius,driveRatio,wheelSpeed,statorAmps,voltage,friction,xy,yaw);
    }
    public double radius() { return Math.hypot(wheelbase,track)/2; }
    private double forcePerAmp() { return KT*driveRatio/wheelRadius; }
    public double staticForce() { return Math.min(friction*mass*9.80665/4,(statorAmps-FREE_AMPS)*forcePerAmp()); }
    private double backEmf() { return driveRatio/(wheelRadius*KV); }
    public double availableForce(double speed) {
        return Math.max(0, Math.min(staticForce(),((voltage-backEmf()*speed)/R-FREE_AMPS)*forcePerAmp()));
    }
    public double speedCap() { return Math.min(wheelSpeed,(voltage-R*FREE_AMPS)/backEmf()); }
    public double current(double force) { return FREE_AMPS+force/forcePerAmp(); }
    public double volts(double speed,double force) { return speed*backEmf()+current(force)*R; }

    /** Reserve the worst rotational load before solving the local translation envelope.
     * For stopped angular endpoints synchronization stretches the turn to the full
     * drive time. A bang/coast/bang translation on the true arc gives a lower bound
     * on that time even before accounting for curvature, torque and obstacle costs.
     */
    record Envelope(Limits limits, Ramp ramp, double omegaReserve, double alphaReserve) {}
    Envelope envelope(double length,double startHeading,double endHeading,double speed,double omega) {
        double r=radius(), cap=speedCap();
        double turn=Math.atan2(Math.sin(endHeading-startHeading),Math.cos(endHeading-startHeading));
        boolean spin=turn!=0 || omega!=0;
        boolean moving=length>0;
        double alpha=0, peak=0, omegaCap=maxOmega, alphaCap=maxAlpha;
        if (spin) {
            // Leave capacity for the other axis even on very low-grip or reduced-voltage profiles.
            omegaCap=Math.min(maxOmega, cap*(moving ? .65 : .94)/r);
            alphaCap=Math.min(maxAlpha, availableForce(r*omegaCap)*4*r/inertia*(moving ? .5 : .98));
            if (Math.abs(omega)>omegaCap+1e-12 || alphaCap<=0) throw new IllegalArgumentException("Yaw exceeds module limits");
            Angular a=Angular.minimum(turn,omegaCap,alphaCap,omega,0);
            double minTime=lowerBound(length,speed,Math.min(maxSpeed,cap),maxAcceleration);
            double stretch=omega==0 && a.duration()>0 ? Math.max(1,minTime/a.duration()) : 1;
            peak=Math.max(Math.abs(omega),a.peak()/stretch);
            alpha=alphaCap/(stretch*stretch);
        }
        double rotSpeed=peak*r, rotForce=inertia*alpha/(4*r);
        double force=staticForce()-rotForce;
        double aCap=Math.min(maxAcceleration,4*force/mass);
        double slope=4*forcePerAmp()*backEmf()/(R*mass);
        double intercept=4*(((voltage-backEmf()*rotSpeed)/R-FREE_AMPS)*forcePerAmp()-rotForce)/mass;
        // A positive force reserve keeps the velocity envelope regular near free speed.
        double vCap=Math.min(maxSpeed, Math.min(wheelSpeed-rotSpeed,.995*intercept/slope));
        if (!(vCap>0 && aCap>0)) throw new IllegalArgumentException("No available drive force");
        Ramp ramp=intercept-slope*vCap<aCap ? new Ramp(intercept,slope) : null;
        return new Envelope(new Limits(vCap,aCap,Math.min(maxCentripetal,aCap),omegaCap,alphaCap,
                speed,0,startHeading,endHeading,omega,0),ramp,peak,alpha);
    }
    /** Optimistic duration from a speed magnitude, for pruning only. */
    public static double lowerBound(double length,double initial,double speed,double acceleration) {
        if (length<=0) return 0;
        if (initial>speed || length<initial*initial/(2*acceleration)) return length/Math.max(initial,speed);
        double peak=Math.sqrt(length*acceleration+initial*initial/2);
        return peak<=speed ? (2*peak-initial)/acceleration
                : length/speed+(speed-initial+initial*initial/(2*speed))/acceleration;
    }

    /** Signed world-frame vectors, FL, FR, BL, BR. The symmetric minimum-norm
     * allocation sums to ma and its four moments sum to I alpha. The conservative
     * electrical estimate charges the entire contact force to the drive motor. */
    public record Module(double vx,double vy,double fx,double fy,double speed,
                         double force,double amps,double volts) {}
    public Module module(int index,double heading,double vx,double vy,double omega,
                         double ax,double ay,double alpha) {
        if (index<0 || index>3) throw new IllegalArgumentException("Unknown module");
        double x=index<2 ? wheelbase/2 : -wheelbase/2;
        double y=index%2==0 ? track/2 : -track/2;
        double c=Math.cos(heading), s=Math.sin(heading), rx=c*x-s*y, ry=s*x+c*y;
        double mvx=vx-omega*ry, mvy=vy+omega*rx;
        double turn=inertia*alpha/(wheelbase*wheelbase+track*track);
        double fx=mass*ax/4-turn*ry, fy=mass*ay/4+turn*rx;
        double speed=Math.hypot(mvx,mvy), force=Math.hypot(fx,fy);
        return new Module(mvx,mvy,fx,fy,speed,force,current(force),volts(speed,force));
    }
}
