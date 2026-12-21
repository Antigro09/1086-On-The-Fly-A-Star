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
    static final double[] weights=load();
    final Map<Integer,double[]> inputs=new LinkedHashMap<>();
    final Map<Integer,Double> probabilities=new LinkedHashMap<>();
    final int anchor,patch,plan;
    final double delay,duration;
    final double estimate;

    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay){
        this(route,field,plan,anchor,patch,delay,false);
    }
    Approach(SwerveTrajectory route,Pickup field,int plan,int anchor,int patch,double delay,boolean geometric){
        this.plan=plan;this.anchor=anchor;this.patch=patch;this.delay=delay;
        duration=route.duration();
        // Predict from the proposed trajectory, never the executed follower or post-action pose.
        var samples=new ArrayList<pathplanning.motion.MotionPath.Sample>();
        for(double t=0;t<duration;t+=.04)samples.add(route.sample(t));
        samples.add(route.sample(duration));
        double total=0;
        for(var entry:field.balls.entrySet()){
            Vec2 p=entry.getValue();
            double[] f={Double.POSITIVE_INFINITY,0,0,0,0,0};
            for(var q:samples){
                var d=p.subtract(new Vec2(q.x(),q.y())).rotate(-q.headingRadians());
                double forward=d.x()-.47, lateral=Math.abs(d.y());
                double distance=Math.hypot(forward,lateral);
                if(distance<f[0]){
                    f[0]=distance;f[1]=lateral;f[2]=forward;f[3]=q.speedMps();f[4]=Math.abs(q.omegaRadPerSec());
                }
                f[5]=distance;
            }
            inputs.put(entry.getKey(),f);
            if(weights!=null){
                double chance=geometric?(Math.abs(f[2])<=.12&&f[1]<=.345?1.:0.):predict(f);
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
