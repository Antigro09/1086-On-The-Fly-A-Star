package frc.robot.kitbot;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.util.datalog.*;
import java.util.*;
import java.io.*;
import java.nio.file.*;

/** Offline replay with an explicit simulated microsecond clock and no network server. */
final class RaceLog {
    final DataLogWriter log;
    final Map<String,StructArrayLogEntry<Pose2d>> poses=new HashMap<>();
    final Map<String,DoubleLogEntry> numbers=new HashMap<>();
    final StructArrayLogEntry<Translation3d> pieces;
    final StringLogEntry branches,modelStatus,previousStatus;
    long time;
    static final String ROOT="NT:/Sim1086/";
    RaceLog(DataLogWriter log){
        this.log=log;
        pieces=StructArrayLogEntry.create(log,ROOT+"Fuel3d",Translation3d.struct,1);
        modelStatus=new StringLogEntry(log,ROOT+"Status",1);
        previousStatus=new StringLogEntry(log,ROOT+"BaselineStatus",1);
        branches=new StringLogEntry(log,ROOT+"Branches",1);
    }
    void put(String name,double[] coords){
        var a=new Pose2d[coords.length/3];
        for(int i=0;i<a.length;i++)a[i]=new Pose2d(coords[3*i],coords[3*i+1],new Rotation2d(coords[3*i+2]));
        poses.computeIfAbsent(name,k->StructArrayLogEntry.create(log,ROOT+k,Pose2d.struct,1)).update(a,time);
    }
    void number(String name,double value){
        numbers.computeIfAbsent(name,k->new DoubleLogEntry(log,ROOT+k,1)).append(value,time);
    }
    void record(CompareView r){
        time=1+20000L*r.ticks;
        var a=r.model;var b=r.old;
        put("Robot",CompareView.robot(a));put("BaselineRobot",CompareView.robot(b));
        put("Route",a.path);put("BaselineRoute",b.path);
        put("Next",CompareView.preview(a.decision==null?null:a.decision.best().second()));
        put("Goal",a.route==null?new double[0]:new double[]{a.goal.x(),a.goal.y(),0});
        put("Obstacles",a.obstacles);put("Fuel",LiveSim.poses(a.intake.balls.values()));
        pieces.update(a.intake.balls.values().stream().map(p->new Translation3d(p.x(),p.y(),.075))
                .toArray(Translation3d[]::new),time);
        var traffic=a.actual().poses(r.ticks*LiveSim.DT);
        put("Opponents",traffic);put("CrossingWest",Arrays.copyOfRange(traffic,0,3));
        put("CrossingEast",Arrays.copyOfRange(traffic,3,6));
        number("Collected",a.intake.collected);number("BaselineCollected",b.intake.collected);
        number("Elapsed",a.elapsed);number("BaselineTime",b.elapsed);
        number("SelectedFuel",a.chosen);number("BaselineTarget",b.chosen);
        number("ExpectedPickup",a.action==null?-1:a.action.estimate);
        number("Seed",a.seed);number("SolveMs",a.ms);
        if(r.updated!=null){
            Stress.metrics(a,"",this::number);Stress.metrics(b,"Baseline",this::number);
            put("Tracks",LiveSim.poses(a.observed().balls.values()));
            put("PredictedOpponents",a.traffic.poses(a.elapsed+.55));
            put("BaselineFuel",LiveSim.poses(b.intake.balls.values()));
        }
        if(r.v5)r.exitData(this::number,this::put);
        if(r.free)r.readback.send(a,this::number,this::put);
        modelStatus.update(a.status,time);previousStatus.update(b.status,time);
        branches.update(CompareView.explain(a),time);
    }
    static void export(String[] args)throws Exception{
        long seed=Long.parseLong(args[1]);
        boolean video=args.length>3&&args[3].equals("frames");
        var dir=Files.createDirectory(Path.of(args[2]));
        boolean v5=args[0].equals("--v5-record");
        boolean v4=v5||args[0].equals("--v4-record");
        boolean free=v4||args[0].equals("--free-record");
        boolean stress=free||args[0].equals("--stress-record");
        var r=new CompareView(seed,video,stress,free,v4,v5);
        try(var log=new DataLogWriter(dir.resolve((v5?"v5-":v4?"v4-":free?"free-":stress?"stress-":"compare-")+seed+".wpilog").toString());
            var trace=new PrintWriter(Files.newBufferedWriter(dir.resolve("trace.csv")))){
            var writer=new RaceLog(log);
            trace.println("seed,time,plan,baseline_here,rank,target,next,expected,delay,drive,extra,second_wait,second_drive,score,ball,probability,near,lateral,forward,speed,turn,end,"+(stress?"closing,slip,dwell,neighbors,age,scatter,":"")+(free?"rolling,drag,allowance,shift,horizon,raw,":"")+(v5?"exits,exit_penalty_s,":"")+"hidden");
            int last=-1;
            while(true){
                writer.record(r);
                // Drain the synchronous native buffer during long, high-rate replays.
                if(r.ticks%25==0)log.flush();
                if(last!=r.model.plans&&r.model.decision!=null){
                    last=r.model.plans;
                    write(trace,r.model);
                    System.out.println(Display.fmt("%.2f  model %d  old %d  ",r.model.elapsed,r.model.chosen,r.old.chosen)+CompareView.explain(r.model));
                }
                if(video&&r.ticks%2==0){
                    var image=new java.awt.image.BufferedImage(1008,1136,java.awt.image.BufferedImage.TYPE_INT_RGB);
                    var g=image.createGraphics();r.draw(g,image.getWidth(),image.getHeight());g.dispose();
                    javax.imageio.ImageIO.write(image,"jpg",dir.resolve(Display.fmt("%05d.jpg",r.ticks/2)).toFile());
                }
                if(r.ended())break;
                r.advance();
            }
            if(trace.checkError())throw new IOException("trace write failed");
            log.flush();
            System.out.println(Display.fmt("model %.2f s %d  baseline %.2f s %d",r.model.elapsed,r.model.intake.collected,r.old.elapsed,r.old.intake.collected));
        }
    }
    static void write(PrintWriter out,LiveSim s){
        int rank=0;
        for(var f:s.decision.futures()){
            rank++;
            var first=f.first().forecast();
            var second=f.second()==null?null:f.second().forecast();
            for(var e:first.inputs.entrySet()){
                out.print(s.seed+","+(s.elapsed-s.t)+","+s.plans+","+s.decision.incumbent()+","+rank+","+first.anchor+","+
                        (second==null?-1:second.anchor)+","+first.estimate+","+first.delay+","+first.duration+","+
                        f.extra()+","+(second==null?0:second.delay)+","+(second==null?0:second.duration)+","+f.score()+","+
                        e.getKey()+","+first.probabilities.get(e.getKey()));
                for(double x:e.getValue())out.print(","+x);
                if(first.motion.containsKey(e.getKey()))
                    for(double x:first.motion.get(e.getKey()))out.print(","+x);
                if(s.escape!=null)out.print(","+f.escape().exits()+","+f.escape().extraSeconds());
                var h=new StringJoiner("|");
                for(double v:s.net==null?Approach.hidden(e.getValue()):s.net.hidden(e.getValue()))h.add(Double.toString(v));
                out.println(","+h);
            }
        }
    }
}
