package frc.robot.kitbot;

import edu.wpi.first.networktables.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.awt.*;
import java.awt.event.*;
import java.awt.image.BufferedImage;
import java.util.List;
import java.util.*;
import javax.swing.*;
import javax.imageio.ImageIO;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend.*;
import pathplanning.backend.AStarPlannerBackend;
import pathplanning.motion.*;

/** Desktop-only kinematics. No HAL, motor objects, Driver Station, NT client or deploy path. */
public final class LiveSim {
    static final double W=16.541,H=8.0692,DT=.02;
    static final SwerveModel model=SwerveModel.rebuilt();
    static final FieldIdentity field=new FieldIdentity("practice","measured-home","local-nwu-v1");
    static final Bounds bounds=new Bounds(0,0,W,H);
    static final Footprint body=new Footprint(.811,.811);
    static final long budget=140_000_000;
    final SwerveFollower follower=new SwerveFollower(model);
    final ArrayList<Vec2> blocks=new ArrayList<>(), balls=new ArrayList<>();
    Vec2 goal;
    double x,y,yaw,vx,vy,omega,t,ms;
    int plans,chosen;
    boolean fuel,paused,dirty,braking;
    String status;
    SwerveTrajectory route;
    double[] path={}, obstacles={}, pieces={};
    static Vec2 point(double x,double y){return new Vec2(x,y);}
    LiveSim(){reset();}
    void reset(){
        blocks.clear();blocks.addAll(List.of(point(4.62,4.035),point(11.92,4.035),point(8.27,5.4)));
        balls.clear();balls.addAll(List.of(point(4.2,1.4),point(13.6,5.18),point(13.8,5.2),point(13.6,5.38),point(13.8,5.38)));
        x=1.6;y=3.5;yaw=vx=vy=omega=0;goal=point(14.6,4.9);chosen=-1;paused=false;fuel=false;edit();
    }
    void edit(){
        dirty=true;route=null;path=new double[0];status="Planning";braking=false;
    }
    List<Obstacle> map(){
        var list=new ArrayList<Obstacle>();
        for(int i=0;i<blocks.size();i++)
            list.add(new Obstacle("block"+i,blocks.get(i),i<2?.63:.38,0,Long.MAX_VALUE,false));
        return list;
    }
    static double[] poses(List<Vec2> points){
        double[] data=new double[points.size()*3];int i=0;
        for(var p:points){data[i++]=p.x();data[i++]=p.y();i++;}
        return data;
    }
    void solve(){
        final long start=System.nanoTime();
        dirty=false;plans++;t=0;follower.reset();
        var map=map();
        var arena=new Arena(bounds,body,.91,.07,.10,1,map,6);
        var pose=new Pose2(point(x,y),yaw);
        var velocity=new Velocity2(point(vx,vy),omega);
        var opt=FuelPlanner.options(arena);
        var backend=new AStarPlannerBackend(opt,System::nanoTime,()->1L);
        pieces=poses(fuel?balls:List.of());
        obstacles=poses(blocks);
        if(fuel){
            var targets=new ArrayList<FuelPlanner.Target>();
            for(var p:balls)targets.add(new FuelPlanner.Target(targets.size()+1,p,.95,.025));
            var scene=new FuelPlanner.Scene(1,1,plans,1,pose,velocity,targets,map,chosen);
            var result=new FuelPlanner(arena,()->1L,budget,backend,model).plan(scene);
            status=result.reason();
            if(result.plan()!=null){
                var plan=result.plan();
                chosen=(int)plan.choice().anchor().id();
                goal=plan.choice().goal().position();
                route=plan.trajectory();
                status="FUEL #"+chosen+"   ·   "+plan.choice().count()+" in reach";
            } else chosen=-1;
        }else{
            var request=new Request("desktop-"+plans,"goal",1,1,1,field,pose,velocity,
                new Goal(new Pose2(goal,0),.065,.1,.08),body,
                new Constraints(model.maxSpeed(),model.maxAcceleration(),model.maxOmega()),
                bounds,map,1,110001,new SearchBudget(start,budget),()->false);
            var result=backend.plan(request);
            status=result.status().name();
            if(result.status()==Status.SUCCESS){
                route=AStarPlannerBackend.timeRoute(request,result.path().points(),opt,model,false);
                status=route==null?"No timed curve":"Following";
            }
        }
        ms=(System.nanoTime()-start)/1e6;
        if(route==null){
            braking=Math.hypot(vx,vy)>.001||Math.abs(omega)>.001;
            return;
        }
        int n=Math.max(2,(int)Math.ceil(route.duration()/.04)+1);
        path=new double[n*3];
        for(int i=0;i<n;i++){
            var p=route.sample(route.duration()*i/(n-1));
            path[3*i]=p.x();path[3*i+1]=p.y();path[3*i+2]=p.headingRadians();
        }
    }
    void tick(){
        if(dirty)solve();
        if(paused||"At goal".equals(status))return;
        double a=vx,b=vy,w=omega;
        if(route!=null){
            var cmd=follower.calculate(route.sample(t),route.sample(t+DT),x,y,yaw,vx,vy,omega,DT);
            vx=cmd.vx();vy=cmd.vy();omega=cmd.omega();t+=DT;
            if(t>=route.duration()&&Math.hypot(vx,vy)<.025&&Math.abs(omega)<.03){
                var dest=route.sample(route.duration());
                if(Math.hypot(dest.x()-x,dest.y()-y)<.065){
                    status="At goal";vx=vy=omega=0;
                }
            }
        }else if(braking){
            double k=Math.max(0,1-model.maxAcceleration()*DT/Math.max(.00001,Math.hypot(vx,vy)));
            vx*=k;vy*=k;
            omega=Math.copySign(Math.max(0,Math.abs(omega)-model.maxAlpha()*DT),omega);
            if(k==0&&omega==0){dirty=true;braking=false;}
        }else return;
        var start=point(x,y);
        var end=point(x+(a+vx)*DT/2,y+(b+vy)*DT/2);
        var map=map();
        if(!FuelPlanner.clear(new Arena(bounds,body,.91,.07,.10,1,map,6),start,end,map,1)){
            vx=vy=omega=0;route=null;path=new double[0];braking=false;status="Blocked";return;
        }
        x=end.x();y=end.y();yaw+=(w+omega)*DT/2;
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
        int last=-1;
        Feed(){
            nt.startServer("","127.0.0.1",1735,5810);
            out.getEntry("Mode").setString("Desktop simulation only");
        }
        void send(LiveSim s){
            publish("Robot",new double[]{s.x,s.y,s.yaw});
            out.getEntry("SpeedMps").setDouble(Math.hypot(s.vx,s.vy));
            out.getEntry("Status").setString(s.paused?"Paused":s.status);
            out.getEntry("TimeSec").setDouble(s.t);
            if(last!=s.plans||s.path.length==0){
                last=s.plans;
                publish("Goal",s.fuel&&s.chosen<1?new double[0]:
                    new double[]{s.goal.x(),s.goal.y(),s.path.length==0?0:s.path[s.path.length-1]});
                publish("Route",s.path);
                publish("Obstacles",s.obstacles);
                publish("Fuel",s.pieces);
                out.getEntry("Replan").setDouble(last);
                out.getEntry("SolveMs").setDouble(s.ms);
                out.getEntry("SelectedFuel").setDouble(s.fuel?s.chosen:-1);
            }
            nt.flush();
        }
        public void close(){outputs.values().forEach(StructArrayPublisher::close);nt.stopServer();nt.close();}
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
        final BufferedImage fieldImage;
        int drag=-1;
        Editor(LiveSim s)throws Exception{
            sim=s;
            fieldImage=ImageIO.read(LiveSim.class.getResource("/dashboard/2026-field.png"));
            setPreferredSize(new Dimension(690,337));
            var mouse=new MouseAdapter(){
                public void mousePressed(MouseEvent e){
                    var p=position(e);
                    drag=-1;
                    for(int i=0;i<s.blocks.size();i++)
                        if(dist(p,s.blocks.get(i))<(i<2?.63:.38)){drag=i;break;}
                    if(s.fuel&&drag<0){
                        for(int i=0;i<s.balls.size();i++)
                            if(dist(p,s.balls.get(i))<.21){drag=i+10;break;}
                        if(drag<0){drag=10+s.balls.size();s.balls.add(p);}
                    }
                    mouseDragged(e);
                }
                public void mouseDragged(MouseEvent e){
                    var p=position(e);
                    if(drag>=10)s.balls.set(drag-10,p);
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
                         Math.max(0,Math.min(H,H-H*e.getY()/getHeight())));
        }
        protected void paintComponent(Graphics g){
            Graphics2D c=(Graphics2D)g.create();
            c.drawImage(fieldImage,0,0,getWidth(),getHeight(),256,113,3939,1914,null);
            c.setColor(new Color(0,8,20,135));c.fillRect(0,0,getWidth(),getHeight());
            c.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
            c.translate(0,getHeight());c.scale(getWidth()/W,-getHeight()/H);
            c.setStroke(new BasicStroke(.075f));
            for(var b:sim.map()){
                var p=b.centerM();double r=b.radiusM();
                c.setColor(new Color(212,61,60,210));c.fill(new java.awt.geom.Ellipse2D.Double(p.x()-r,p.y()-r,2*r,2*r));
            }
            if(sim.fuel)for(var p:sim.balls){
                c.setColor(Color.YELLOW);c.fill(new java.awt.geom.Ellipse2D.Double(p.x()-.11,p.y()-.11,.22,.22));
            }
            c.setColor(new Color(79,255,201));
            double[] a=sim.path;
            for(int i=3;i<a.length;i+=3)c.draw(new java.awt.geom.Line2D.Double(a[i-3],a[i-2],a[i],a[i+1]));
            if(!sim.fuel||sim.chosen>0){
                c.setColor(Color.ORANGE);
                c.draw(new java.awt.geom.Ellipse2D.Double(sim.goal.x()-.29,sim.goal.y()-.29,.58,.58));
            }
            c.translate(sim.x,sim.y);c.rotate(sim.yaw);
            c.setColor(new Color(24,105,243));c.fill(new java.awt.geom.Rectangle2D.Double(-.405,-.405,.81,.81));
            c.setColor(Color.WHITE);c.draw(new java.awt.geom.Line2D.Double(0,0,.405,0));
            c.dispose();
        }
    }
    public static void main(String[] args)throws Exception{
        if(Arrays.asList(args).contains("--test")){test();return;}
        var feed=new Feed();
        Runtime.getRuntime().addShutdownHook(new Thread(feed::close));
        var s=new LiveSim();s.paused=true;
        var editor=new Editor(s);
        SwingUtilities.invokeLater(()->{
            var frame=new JFrame("1086   /   Live A*   ·   Desktop only");
            frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
            var controls=new JPanel();
            var play=new JButton("Run");
            var reset=new JButton("Reset");
            var mode=new JCheckBox("Choose FUEL");
            var label=new JLabel(" ");
            var hint=new JLabel(" ",SwingConstants.CENTER);
            play.addActionListener(e->s.paused=!s.paused);
            reset.addActionListener(e->{s.reset();s.paused=true;mode.setSelected(false);});
            mode.addActionListener(e->{s.fuel=mode.isSelected();s.chosen=-1;s.edit();});
            controls.add(play);controls.add(reset);controls.add(mode);controls.add(label);
            frame.add(controls,BorderLayout.NORTH);frame.add(editor);
            frame.add(hint,BorderLayout.SOUTH);frame.pack();frame.setLocation(18,55);frame.setVisible(true);
            new javax.swing.Timer(20,e->{
                s.tick();feed.send(s);
                play.setText(s.paused?"Run":"Pause");
                label.setText(String.format("%s   |   %.2f m/s   |   #%d   %.1f ms",s.status,Math.hypot(s.vx,s.vy),s.plans,s.ms));
                hint.setText((s.fuel?"Click to add FUEL or drag yellow balls":"Click or drag to move the orange goal")+
                    "   ·   Drag red obstacles   ·   NT4 clients "+feed.nt.getConnections().length);
                editor.repaint();
            }).start();
        });
    }
}
