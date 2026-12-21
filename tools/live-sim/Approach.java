package frc.robot.kitbot;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import pathplanning.motion.SwerveTrajectory;

/** One frozen pre-action snapshot. Labels are joined by stable ball ID only on completion. */
final class Approach {
    static final int INPUTS=6,HIDDEN=12;
    static final String HEADER="seed,plan,ball,anchor,patch,delay,duration,near,lateral,forward,speed,turn,end,picked";
    static final String STRESS_HEADER=HEADER.replace(",picked",",closing,slip,dwell,neighbors,age,scatter,picked");
    static final double[] weights=load();
    final Map<Integer,double[]> motion=new LinkedHashMap<>();
    final Map<Integer,double[]> inputs=new LinkedHashMap<>();
    final Map<Integer,Double> probabilities=new LinkedHashMap<>();
    final int anchor,patch,plan;
    final double delay,duration;
    final double estimate;

    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay){
        this(route,field,plan,anchor,patch,delay,false);
    }
    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay,boolean geometric){
        this(route,field,plan,anchor,patch,delay,geometric,null,null,0);
    }
    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay,boolean geometric,
             Observations sensor,PickupNet net,double now){
        this(route,field,plan,anchor,patch,delay,geometric,sensor,net,now,0);
    }
    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay,boolean geometric,
             Observations sensor,PickupNet net,double now,double offset){
        this.plan=plan;this.anchor=anchor;this.patch=patch;this.delay=delay;
        duration=route.duration();
        // Predict from the proposed trajectory, never the executed follower or post-action pose.
        var samples=new ArrayList<pathplanning.motion.MotionPath.Sample>();
        for(double t=0;t<duration;t+=.04)samples.add(route.sample(t));
        samples.add(route.sample(duration));
        double total=0;
        for(var entry:field.balls.entrySet()){
            Vec2 p=entry.getValue();
            var m=sensor==null?null:sensor.memory.get(entry.getKey());
            double encounter=now;
            double[] f={Double.POSITIVE_INFINITY,0,0,0,0,0};
            double closing=0,slip=0,dwell=0,prev=0;
            for(var q:samples){
                double when=now+offset+delay+q.timeSec();
                var center=m==null?p:m.at(when);
                var d=center.subtract(new Vec2(q.x(),q.y())).rotate(-q.headingRadians());
                double forward=d.x()-.47, lateral=Math.abs(d.y());
                double distance=Math.hypot(forward,lateral);
                if(sensor!=null){
                    if(d.x()>=.44&&d.x()<=.59&&lateral<.335)dwell+=q.timeSec()-prev;
                    prev=q.timeSec();
                    if(distance<f[0]){
                        encounter=when;
                        var v=new Vec2(q.vxMps(),q.vyMps()).subtract(m==null?Roller.ZERO:m.speedAt(when)).rotate(-q.headingRadians());
                        closing=v.x()-q.omegaRadPerSec()*d.y();
                        slip=Math.abs(v.y()+q.omegaRadPerSec()*d.x());
                    }
                }
                if(distance<f[0]){
                    f[0]=distance;f[1]=lateral;f[2]=forward;f[3]=q.speedMps();f[4]=Math.abs(q.omegaRadPerSec());
                }
                f[5]=distance;
            }
            if(sensor!=null){
                f=Arrays.copyOf(f,12);
                f[6]=closing;f[7]=slip;f[8]=dwell;
                for(var b:field.balls.values())if(b!=p&&b.subtract(p).norm()<.34)f[9]++;
                f[10]=sensor.age(entry.getKey(),now);
                f[11]=sensor.scatter.getOrDefault(entry.getKey(),.06);
            }
            inputs.put(entry.getKey(),f);
            if(weights!=null){
                double chance=net!=null?net.predict(f):geometric?(Math.abs(f[2])<=.12&&f[1]<=.345?1.:0.):predict(f);
                if(m!=null){
                    motion.put(entry.getKey(),new double[]{m.speedAt(now).norm(),m.fit.deceleration(),
                        m.radius(encounter),m.at(encounter).subtract(p).norm(),encounter-now,chance});
                    chance*=Math.exp(-1.1*Math.max(0,m.radius(encounter)-.18));
                }
                probabilities.put(entry.getKey(),chance);
                total+=chance;
            }
        }
        estimate=weights==null?-1:total;
    }
    void log(PrintWriter out,long seed,Pickup after){
        if(out==null)return;
        for(var entry:inputs.entrySet()){
            int id=entry.getKey();
            out.print(seed+","+plan+","+id+","+anchor+","+patch+","+delay+","+duration);
            for(double v:entry.getValue())out.print(","+v);
            out.println(after.balls.containsKey(id)?",0":",1");
        }
    }
    static double[] load(){
        try(var in=Approach.class.getResourceAsStream("/pickup-v1.txt")){
            if(in==null)return null;
            var words=new String(in.readAllBytes(),StandardCharsets.UTF_8).trim().split("\\s+");
            if(!words[0].equals("sim-pickup-v1")||words.length!=2+HIDDEN*(INPUTS+2))return null;
            double[] w=new double[words.length-1];
            for(int i=0;i<w.length;i++){
                w[i]=Double.parseDouble(words[i+1]);
                if(!Double.isFinite(w[i]))return null;
            }
            return w;
        }catch(IOException|NumberFormatException bad){return null;}
    }
    static double[] hidden(double[] f){
        double[] values=new double[HIDDEN];
        for(int j=0;j<HIDDEN;j++){
            int base=j*(INPUTS+1);
            double a=weights[base+INPUTS];
            for(int i=0;i<INPUTS;i++)a+=weights[base+i]*f[i];
            values[j]=Math.tanh(a);
        }
        return values;
    }
    static double predict(double[] f){
        double out=weights[weights.length-1];
        double[] values=hidden(f);
        for(int j=0;j<HIDDEN;j++)out+=weights[HIDDEN*(INPUTS+1)+j]*values[j];
        return 1/(1+Math.exp(-out));
    }
}
