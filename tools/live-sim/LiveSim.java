package frc.robot.kitbot;

import edu.wpi.first.networktables.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.awt.*;
import java.awt.event.*;
import java.util.List;
import java.util.*;
import javax.swing.*;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend.*;
import pathplanning.backend.AStarPlannerBackend;
import pathplanning.motion.*;

/** Desktop-only kinematics. No HAL, motor objects, Driver Station, NT client or deploy path. */
public class LiveSim {
    static final double W=16.541,H=8.0692,DT=.02;
    static final SwerveModel model=SwerveModel.rebuilt();
    static final FieldIdentity field=new FieldIdentity("practice","measured-home","local-nwu-v1");
    static final Bounds bounds=new Bounds(0,0,W,H);
    static final Footprint body=new Footprint(.811,.811);
    static final long budget=140_000_000;
    final SwerveFollower follower;
    final ArrayList<Vec2> blocks=new ArrayList<>();
    final Pickup intake=new Pickup();
    Escape escape;
    void fifth(long seed,PickupNet net,boolean preflight,boolean selective,boolean walls){
        experiment(seed,net,true,true);
        escape=new Escape(preflight,selective,walls);
    }
    Stress stress;
    PickupNet net;
    Pickup observed(){return stress==null?intake:stress.sensor.tracks;}
    Traffic actual(){return stress==null?traffic:stress.truth;}
    Approach forecast(SwerveTrajectory r,int id,int count,double delay){
        return new Approach(r,observed(),plans,id,count,delay,geometric,
            stress==null?null:stress.sensor,net,elapsed);
    }
    void challenge(long nextSeed,boolean reactive,PickupNet net){
        learned=true;start(nextSeed,true,true);
        stress=new Stress(this,reactive);this.net=net;
    }
    boolean free(){return stress!=null&&stress.free;}
    boolean temporal(){return free()&&stress.sensor.temporal;}
    void roaming(long seed,boolean temporal,PickupNet net){
        learned=true;start(seed,true,true);
        stress=new Stress(this,true,true,temporal);this.net=net;
    }
    void experiment(long seed,PickupNet net,boolean tracking,boolean turns){
        learned=true;start(seed,true,true);
        stress=new Stress(this,true,true,true,tracking,turns);this.net=net;
    }
    Vec2 predict(int id,double ahead){
        return temporal()?stress.sensor.predict(id,elapsed+ahead):observed().balls.get(id);
    }
    Traffic traffic=new Traffic(0,false);
    long seed=1086;
    double elapsed,wait,waited,minGap;
    int detours,holds,finished,guardStops,patch;
    Approach action;
    java.io.PrintWriter log;
    Vec2 goal;
    double x,y,yaw,vx,vy,omega,t,ms;
    int plans,chosen;
    boolean fuel,paused,dirty,braking,done;
    String status;
    SwerveTrajectory route;
    double[] path={}, obstacles={};
    static Vec2 point(double x,double y){return new Vec2(x,y);}
    boolean learned,geometric;
    Rollout.Decision decision;
    LiveSim(){this(true);}
    LiveSim(boolean initialize){this(initialize,model);}
    LiveSim(boolean initialize,SwerveModel feedback){
        follower=new SwerveFollower(feedback);
        if(initialize)reset();
    }
    void reset(){start(seed,false,false);}
    void start(long nextSeed,boolean auto,boolean opponents){
        stress=null;net=null;escape=null;seed=nextSeed;
        traffic=new Traffic(seed,opponents);
        blocks.clear();blocks.addAll(List.of(point(4.62,4.035),point(11.92,4.035),point(8.27,5.4)));
        intake.layout(seed,arena(map()));
        x=1.6;y=3.5;yaw=vx=vy=omega=t=elapsed=waited=0;
        goal=point(14.6,4.9);chosen=-1;paused=false;fuel=auto;
        holds=detours=finished=guardStops=0;minGap=Double.POSITIVE_INFINITY;
        edit();
    }
    void edit(){
        decision=null;dirty=true;done=false;route=null;action=null;wait=0;path=new double[0];status="Planning";braking=false;
    }
    List<Obstacle> map(){
        var list=new ArrayList<Obstacle>();
        for(int i=0;i<blocks.size();i++)
            list.add(new Obstacle("block"+i,blocks.get(i),i<2?.63:.38,0,Long.MAX_VALUE,false));
        return list;
    }
    double standoff(){return Pickup.STANDOFF;}
    Arena arena(List<Obstacle> map){
        return new Arena(bounds,body,standoff(),.07,.10,1,map,Math.max(1,observed().balls.size()));
    }
    static double[] poses(Collection<Vec2> points){
        double[] data=new double[points.size()*3];int i=0;
        for(var p:points){data[i++]=p.x();data[i++]=p.y();i++;}
        return data;
    }
    Pose2 pose(){return new Pose2(point(x,y),yaw);}
    Velocity2 velocity(){return new Velocity2(point(vx,vy),omega);}
    boolean moving(){return Math.hypot(vx,vy)>.001||Math.abs(omega)>.001;}

    double tolerance(Pose2 dest,List<Obstacle> map){
        if(escape==null||!escape.walls)return .065;
        // A* includes the requested goal tolerance in its terminal sweep.
        // Require precision at the edge and honor it in the follower too.
        var p=dest.position();
        var a=arena(map);
        double near=Math.min(Math.min(p.x(),W-p.x()),Math.min(p.y(),H-p.y()));
        return near<a.margin()+.105||!FuelPlanner.clear(a,p,p,map,1,.105)?.002:.065;
    }
    SwerveTrajectory direct(Pose2 dest,List<Obstacle> map,long start){
        var opt=FuelPlanner.options(arena(map));
        var backend=new AStarPlannerBackend(opt,System::nanoTime,()->1L);
        var request=new Request("desktop-"+plans,"goal",1,1,1,field,pose(),velocity(),
            new Goal(dest,tolerance(dest,map),.1,.08),body,
            new Constraints(model.maxSpeed(),model.maxAcceleration(),model.maxOmega()),
            bounds,map,1,110001,new SearchBudget(start,budget),()->false);
        var result=backend.plan(request);
        if(result.status()!=Status.SUCCESS)return null;
        return AStarPlannerBackend.timeRoute(request,result.path().points(),opt,model,false);
    }

    // Side approaches for a leftover ball that is too close or behind a barrier.
    void recover(List<Obstacle> map,List<FuelPlanner.Target> targets,long start){
        targets.sort(Comparator.comparingDouble(p->pose().toRobot(p.center()).norm()));
        for(var target:targets){
            if(escape!=null&&escape.walls&&escape.edge(this,target,map,start))return;
            double base=FuelPlanner.heading(target.center().subtract(pose().position()));
            for(int k:new int[]{2,-2,4,-4,6,-6,8}){
                if(System.nanoTime()-start>=budget)return;
                double angle=base+k*Math.PI/8;
                var candidate=target.center().subtract(FuelPlanner.unit(angle).scale(standoff()));
                if(!FuelPlanner.clear(arena(map),candidate,candidate,map,1)||
                        !FuelPlanner.visible(candidate,target,map))continue;
                var trial=direct(new Pose2(candidate,angle),map,start);
                if(trial==null)continue;
                goal=candidate;route=trial;chosen=(int)target.id();patch=1;return;
            }
        }
    }

    void select(List<Obstacle> map,long start){
        var targets=new ArrayList<FuelPlanner.Target>();
        observed().balls.forEach((id,p)->targets.add(new FuelPlanner.Target(id,
            predict(id,Math.sqrt(p.subtract(pose().position()).norm())),.95,.025)));
        var scene=new FuelPlanner.Scene(1,1,plans,1,pose(),velocity(),targets,map,chosen);
        var arena=arena(map);
        var backend=new AStarPlannerBackend(FuelPlanner.options(arena),System::nanoTime,()->1L);
        var result=new FuelPlanner(arena,()->1L,budget,backend,model).plan(scene);
        chosen=-1;
        if(result.plan()!=null){
            var plan=result.plan();
            chosen=(int)plan.choice().anchor().id();
            goal=plan.choice().goal().position();
            route=plan.trajectory();patch=plan.choice().count();
        }else if(!moving())recover(map,targets,start);
    }

    void schedule(List<Obstacle> map,long start){
        var slot=traffic.schedule(route,elapsed,!moving());
        if(slot.delay()>.6 && slot.conflict()!=null && System.nanoTime()-start<budget){
            // Add the predicted conflict to the spatial planner only for this alternative.
            var alternate=new ArrayList<>(map);
            alternate.add(new Obstacle("crossing",slot.conflict(),.62,0,Long.MAX_VALUE,false));
            var end=route.sample(route.duration());
            var trial=direct(new Pose2(goal,end.headingRadians()),alternate,start);
            if(trial!=null){
                var timing=traffic.schedule(trial,elapsed,!moving());
                if(timing.delay()+trial.duration()+.05<slot.delay()+route.duration()){
                    route=trial;slot=timing;detours++;
                }
            }
        }
        if(!Double.isFinite(slot.delay())){
            status="Crossing blocked";route=null;return;
        }
        wait=slot.delay();
        if(wait>0)holds++;
    }

    void solve(){
        final long start=System.nanoTime();
        dirty=false;plans++;t=0;follower.reset();
        var map=map();
        obstacles=poses(blocks);
        status="No route";
        if(escape!=null){
            escape.selected=Escape.OFF;
            if(escape.walls&&!moving()&&!Stress.canResume(this,pose().position())){
                stress.resume(this);
                if(!stress.recovering())status="Wait for exit";
                ms=(System.nanoTime()-start)/1e6;return;
            }
        }
        if(stress!=null&&(observed().balls.isEmpty()||stress.stale(elapsed))){
            status="Reacquiring";chosen=-1;ms=(System.nanoTime()-start)/1e6;return;
        }
        if(fuel)select(map,start);
        else route=direct(new Pose2(goal,0),map,start);
        int previousHolds=holds, previousDetours=detours;
        if(route!=null)schedule(map,start);
        if(fuel&&learned&&Approach.weights!=null&&!observed().balls.isEmpty()){
            decision=new Rollout(this,map,start).choose(detours>previousDetours);
            if(escape!=null&&escape.preflight&&decision==null&&route!=null){
                route=null;wait=0;action=null;path=new double[0];status="No checked exit";
            }
            if(decision!=null){
                var best=decision.best().first();
                route=best.route();goal=best.goal().position();chosen=best.id();
                action=best.forecast();patch=action.patch;wait=action.delay;
                holds=previousHolds+(wait>0?1:0);
                detours=previousDetours+(best.detour()?1:0);
            }
        }
        ms=(System.nanoTime()-start)/1e6;
        if(route==null){
            chosen=-1;
            braking=moving();
            if(fuel&&stress==null&&intake.balls.isEmpty()){status="Collected all";done=true;}
            return;
        }
        if(fuel&&action==null)action=forecast(route,chosen,patch,wait);
        int n=Math.max(2,(int)Math.ceil(route.duration()/.04)+1);
        path=new double[n*3];
        for(int i=0;i<n;i++){
            var p=route.sample(route.duration()*i/(n-1));
            path[3*i]=p.x();path[3*i+1]=p.y();path[3*i+2]=p.headingRadians();
        }
        status=description();
    }
    String description(){
        if(wait>1e-6)return String.format(Locale.ROOT,"Yield  %.1f s",wait);
        return fuel?"FUEL #"+chosen+"   /   patch "+patch:"Following";
    }
    void tick(){
        if(dirty)solve();
        if(paused||done)return;
        double a=vx,b=vy,w=omega;
        boolean arrived=advanceController();
        boolean wasBraking=brakedThisTick;
        var before=pose();
        var end=point(x+(a+vx)*DT/2,y+(b+vy)*DT/2);
        var map=map();
        double gap=actual().clearance(before.position(),end,elapsed);
        if(gap<.025||!FuelPlanner.clear(arena(map),before.position(),end,map,1)){
            vx=vy=omega=0;route=null;action=null;path=new double[0];braking=false;
            decision=null;status=stress==null?"Blocked · edit or reset":gap<.025?"Traffic guard":"Static guard";
            chosen=-1;guardStops++;done=true;dirty=false;return;
        }
        minGap=Math.min(minGap,gap);
        x=end.x();y=end.y();yaw+=(w+omega)*DT/2;elapsed+=DT;
        if(stress!=null){
            if(wasBraking&&!braking)stress.resume(this);
            stress.roller.step(intake,before,pose(),map,elapsed,stress.sensor);
            stress.sensor.update((int)Math.round(elapsed/DT),intake,actual(),pose().position());
            if(!arrived&&route==null&&intake.balls.isEmpty()){edit();done=true;dirty=false;status="Collected all";return;}
        }else if(fuel && route!=null && t>0)intake.sweep(before,pose(),map,elapsed);
        if(arrived){
            if(!fuel){status="At goal";done=true;return;}
            action.log(log,seed,intake);finished++;
            chosen=-1;edit();
            if(intake.balls.isEmpty()){
                status="Collected all";done=true;dirty=false;
            }
        }
    }

    // Shared by the demo and the observed-state worker. No physics, sensor
    // generation, intake confirmations or ground-truth referee in this step.
    boolean brakedThisTick;
    boolean advanceController(){
        if(stress!=null)stress.monitor(this);
        brakedThisTick=braking;
        boolean arrived=false;
        if(free()&&stress.avoid.steering!=null){
            vx=stress.avoid.steering.x();vy=stress.avoid.steering.y();
            omega=Math.copySign(Math.max(0,Math.abs(omega)-model.maxAlpha()*DT),omega);
        }else if(route!=null){
            if(wait>1e-6){
                wait=Math.max(0,wait-DT);waited+=DT;status=description();
            }else{
                var cmd=follower.calculate(route.sample(t),route.sample(t+DT),x,y,yaw,vx,vy,omega,DT);
                vx=cmd.vx();vy=cmd.vy();omega=cmd.omega();t+=DT;
                if(t>=route.duration()&&Math.hypot(vx,vy)<.025&&Math.abs(omega)<.03){
                    var dest=route.sample(route.duration());
                    double epsilon=escape==null?.065:tolerance(new Pose2(goal,dest.headingRadians()),map());
                    if(Math.hypot(dest.x()-x,dest.y()-y)<epsilon &&
                            Math.abs(org.frcworldstate.core.Geometry.angle(dest.headingRadians()-yaw))<.10){
                        arrived=true;vx=vy=omega=0;
                    }
                }
            }
        }else if(braking){
            double k=Math.max(0,1-model.maxAcceleration()*DT/Math.max(.00001,Math.hypot(vx,vy)));
            vx*=k;vy*=k;
            omega=Math.copySign(Math.max(0,Math.abs(omega)-model.maxAlpha()*DT),omega);
            if(k==0&&omega==0){dirty=true;braking=false;}
        }else if(stress!=null&&stress.recovering()){
            stress.retreatStep(this);
        }else{
            if(stress!=null){
                if(((int)Math.round(elapsed/DT))%9==8)dirty=true;
            }else if(status.equals("Crossing blocked")||status.equals("No route")){
                if(((int)Math.round(elapsed/DT))%25==24)dirty=true;
            }
        }
        return arrived;
    }
    static final class Feed implements AutoCloseable{
        final NetworkTableInstance nt=NetworkTableInstance.create();
        final NetworkTable out=nt.getTable("Sim1086");
        final Map<String,StructArrayPublisher<Pose2d>> outputs=new HashMap<>();
        void publish(String name,double[] a){
            var poses=new Pose2d[a.length/3];
            for(int i=0;i<poses.length;i++)
                poses[i]=new Pose2d(a[3*i],a[3*i+1],new Rotation2d(a[3*i+2]));
            outputs.computeIfAbsent(name,k->out.getStructArrayTopic(k,Pose2d.struct)
                .publish(PubSubOption.periodic(DT))).set(poses);
        }
        final StructArrayPublisher<Translation3d> pieces3d=out.getStructArrayTopic("Fuel3d",Translation3d.struct).publish();
        int lastCount=-1;
        int last=-1;
        double[] lastPath;
        Feed(){
            nt.startServer("","127.0.0.1",1735,5810);
            out.getEntry("Mode").setString("Desktop simulation only");
        }
        void send(LiveSim s){
            publish("Robot",new double[]{s.x,s.y,s.yaw});
            out.getEntry("SpeedMps").setDouble(Math.hypot(s.vx,s.vy));
            out.getEntry("Status").setString(s.status);
            out.getEntry("Paused").setBoolean(s.paused);
            out.getEntry("Seed").setDouble(s.seed);
            out.getEntry("CompletedApproaches").setDouble(s.finished);
            out.getEntry("Yields").setDouble(s.holds);
            out.getEntry("GuardStops").setDouble(s.guardStops);
            out.getEntry("TimeSec").setDouble(s.t);
            var opponents=s.actual().poses(s.elapsed);
            publish("Opponents",opponents);
            // Keep 2D trails independent. A single array joins both crossing robots.
            publish("CrossingWest",opponents.length==0?opponents:Arrays.copyOfRange(opponents,0,3));
            publish("CrossingEast",opponents.length==0?opponents:Arrays.copyOfRange(opponents,3,6));
            if(s.stress!=null||lastCount!=s.intake.balls.size()||last!=s.plans){
                lastCount=s.intake.balls.size();
                publish("Fuel",s.fuel?poses(s.intake.balls.values()):new double[0]);
                pieces3d.set(s.fuel?s.intake.balls.values().stream()
                        .map(p->new Translation3d(p.x(),p.y(),.075)).toArray(Translation3d[]::new):new Translation3d[0]);
            }
            out.getEntry("Collected").setDouble(s.intake.collected);
            out.getEntry("Remaining").setDouble(s.intake.balls.size());
            out.getEntry("Elapsed").setDouble(s.elapsed);
            out.getEntry("YieldSeconds").setDouble(s.wait);
            out.getEntry("Detours").setDouble(s.detours);
            out.getEntry("PatchCount").setDouble(s.action==null?0:s.action.patch);
            out.getEntry("ExpectedPickup").setDouble(s.action==null?-1:s.action.estimate);
            if(last!=s.plans||lastPath!=s.path){
                lastPath=s.path;
                last=s.plans;
                publish("Goal",s.fuel&&(s.chosen<1||s.route==null)?new double[0]:
                    new double[]{s.goal.x(),s.goal.y(),s.path.length==0?0:s.path[s.path.length-1]});
                publish("Route",s.path);
                publish("Obstacles",s.obstacles);

                out.getEntry("Replan").setDouble(last);
                out.getEntry("SolveMs").setDouble(s.ms);
                out.getEntry("SelectedFuel").setDouble(s.fuel?s.chosen:-1);
            }
            nt.flush();
        }
        public void close(){pieces3d.close();outputs.values().forEach(StructArrayPublisher::close);nt.stopServer();nt.close();}
    }
    static void test(){
        LiveSim s=new LiveSim();
        for(int i=0;i<400;i++)s.tick();
        System.out.println("default "+s.status+" "+s.x+" "+s.y);
        if(Math.hypot(s.x-14.6,s.y-4.9)>.08)throw new AssertionError("default route");
        s.reset();
        for(int i=0;i<55;i++)s.tick();
        System.out.println("before "+s.status+" "+s.x+" "+s.y);
        if(s.x<=1.6)throw new AssertionError("no movement");
        int oldPlans=s.plans;double prev=s.x;
        s.goal=point(8,1.5);s.edit();s.tick();
        if(Math.abs(s.x-prev)>.1||s.plans!=oldPlans+1)throw new AssertionError("discontinuous replan");
        for(int i=0;i<500;i++)s.tick();
        System.out.println("after "+s.status+" "+s.x+" "+s.y+" plans "+s.plans);
        if(Math.hypot(s.x-8,s.y-1.5)>.08||s.path.length==0)throw new AssertionError("goal");
        s.goal=s.blocks.get(0);s.edit();s.tick();
        if(s.path.length!=0||s.route!=null)throw new AssertionError("stale route");
        s.reset();s.fuel=true;s.edit();s.tick();
        System.out.println(s.status);
        if(s.chosen<1||s.route==null)throw new AssertionError("fuel");
    }
    static class Editor extends JPanel{
        final LiveSim sim;
        final Display display;
        int drag=-1;
        Editor(LiveSim s)throws Exception{
            sim=s;
            display=new Display();
            setPreferredSize(new Dimension(Display.WIDTH,Display.TOP+Display.HEIGHT+Display.BOTTOM));
            var mouse=new MouseAdapter(){
                public void mousePressed(MouseEvent e){
                    var p=position(e);
                    drag=-2;
                    if(p.y()<=0||p.y()>=H)return;
                    drag=-1;
                    for(int i=0;i<s.blocks.size();i++)
                        if(dist(p,s.blocks.get(i))<(i<2?.63:.38)){drag=i;break;}
                    if(s.fuel&&drag<0){
                        for(var ball:s.intake.balls.entrySet())
                            if(dist(p,ball.getValue())<.18){drag=ball.getKey()+10;break;}
                        if(drag<0){drag=10+s.intake.add(p);}
                    }
                    mouseDragged(e);
                }
                public void mouseDragged(MouseEvent e){
                    var p=position(e);
                    if(drag==-2)return;
                    if(drag>=10)s.intake.balls.replace(drag-10,p);
                    else if(drag>=0)s.blocks.set(drag,p);
                    else if(!s.fuel)s.goal=p;
                    s.edit();
                }
            };
            addMouseListener(mouse);addMouseMotionListener(mouse);
        }
        double dist(Vec2 a,Vec2 b){return Math.hypot(a.x()-b.x(),a.y()-b.y());}
        Vec2 position(MouseEvent e){
            return point(Math.max(0,Math.min(W,W*e.getX()/getWidth())),
                         Math.max(0,Math.min(H,H-H*(e.getY()*(Display.TOP+Display.HEIGHT+Display.BOTTOM)/(double)getHeight()-Display.TOP)/Display.HEIGHT)));
        }
        protected void paintComponent(Graphics g){
            display.draw(g,sim,getWidth(),getHeight());
        }
    }
    public static void main(String[] args)throws Exception{
        if(args.length>0&&List.of("--v5","--v5-record","--guards").contains(args[0]))Comparison.warmUp();
        if(args.length>0&&args[0].equals("--guards")){GuardAudit.run(args);return;}
        if(args.length>0&&List.of("--accuracy","--accuracy4").contains(args[0])){Accuracy.run(args);return;}
        if(args.length>0&&List.of("--versus","--stress","--free","--v4","--v5").contains(args[0])){CompareView.show(args);return;}
        if(args.length>0&&List.of("--record","--stress-record","--free-record","--v4-record","--v5-record").contains(args[0])){RaceLog.export(args);return;}
        if(Arrays.asList(args).contains("--test")){test();Batch.test();Rollout.test();StressTest.run();FreeTest.run();ForecastTest.run();EscapeTest.run();return;}
        if(args.length>0&&List.of("--compare","--samples","--stress-test","--free-test","--v4-test","--v5-test").contains(args[0])){Comparison.batch(args);return;}
        if(args.length>0&&args[0].equals("--batch")){Batch.run(args);return;}
        if(args.length>0&&args[0].equals("--replay")){Batch.replay(args);return;}
        var feed=new Feed();
        Runtime.getRuntime().addShutdownHook(new Thread(feed::close));
        var s=new LiveSim();s.learned=Approach.weights!=null;s.start(1086,true,true);s.paused=!Arrays.asList(args).contains("--demo");
        var editor=new Editor(s);
        SwingUtilities.invokeLater(()->{
            var frame=new JFrame("1086   /   Live A*   ·   Desktop only");
            frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
            var controls=new JPanel();
            var play=new JButton("Run");
            var reset=new JButton("Reset");
            var shuffle=new JButton("New field");
            var mode=new JCheckBox("Auto FUEL",true);
            var bots=new JCheckBox("Traffic",true);
            var policy=new JCheckBox("World model",s.learned);
            policy.setEnabled(Approach.weights!=null);
            policy.addActionListener(e->{s.learned=policy.isSelected();s.chosen=-1;s.edit();});
            var hint=new JLabel(" ",SwingConstants.CENTER);
            play.addActionListener(e->{
                if(s.done)s.start(s.seed,s.fuel,bots.isSelected());
                else s.paused=!s.paused;
            });
            reset.addActionListener(e->{s.start(s.seed,s.fuel,bots.isSelected());s.paused=true;});
            shuffle.addActionListener(e->{s.start(s.seed+1,true,bots.isSelected());mode.setSelected(true);});
            mode.addActionListener(e->{
                s.fuel=mode.isSelected();s.chosen=-1;
                if(!s.fuel)s.goal=point(14.6,4.9);
                s.edit();
            });
            bots.addActionListener(e->{s.traffic=new Traffic(s.seed,bots.isSelected());s.edit();});
            controls.add(play);controls.add(reset);controls.add(shuffle);controls.add(mode);controls.add(bots);controls.add(policy);
            frame.add(controls,BorderLayout.NORTH);frame.add(editor);
            frame.add(hint,BorderLayout.SOUTH);frame.pack();frame.setLocation(8,55);frame.setVisible(true);
            new javax.swing.Timer(20,e->{
                ((javax.swing.Timer)e.getSource()).setDelay(s.paused||s.done?60:20);
                s.tick();feed.send(s);
                play.setText(s.done?"Replay":s.paused?"Run":"Pause");
                hint.setText((s.fuel?"Click to add FUEL or drag yellow balls":"Click or drag to move the orange goal")+
                    "   ·   Drag purple obstacles   ·   NT4 clients "+feed.nt.getConnections().length);
                editor.repaint();
            }).start();
        });
    }
}
