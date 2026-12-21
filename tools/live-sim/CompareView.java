package frc.robot.kitbot;

import java.awt.*;
import java.util.*;
import java.util.List;
import javax.swing.*;

/** Independent worlds share only a seed and simulation clock. No edits during a comparison. */
final class CompareView {
    final LiveSim model=new LiveSim(),old=new LiveSim();
    final Display display;
    final PickupNet updated;
    boolean paused=true;
    final boolean free,v4,v5;
    final Readback readback=new Readback();
    int ticks;
    CompareView(long seed,boolean graphics,boolean stress)throws Exception{
        this(seed,graphics,stress,false);
    }
    CompareView(long seed,boolean graphics,boolean stress,boolean free)throws Exception{
        this(seed,graphics,stress,free,false);
    }
    CompareView(long seed,boolean graphics,boolean stress,boolean free,boolean v4)throws Exception{
        this(seed,graphics,stress,free,v4,false);
    }
    CompareView(long seed,boolean graphics,boolean stress,boolean free,boolean v4,boolean v5)throws Exception{
        this.v5=v5;
        this.v4=v4;
        this.free=free;
        updated=stress||free?PickupNet.bundled():null;
        if(Approach.weights==null)throw new IllegalStateException("Missing pickup forecast weights");
        display=graphics?new Display():null;
        reset(seed);
    }
    void reset(long seed){
        ticks=0;
        model.learned=true;
        for(var s:List.of(model,old)){
            if(v5&&s==model)s.fifth(seed,updated,true,true,true);
            else if(v5||(v4&&s==model))s.experiment(seed,updated,true,true);
            else if(free)s.roaming(seed,v4||s==model,updated);
            else if(updated!=null)s.challenge(seed,s==model,s==model?updated:null);
            else s.start(seed,true,true);
            s.plans=0;
            s.paused=true;s.tick();s.paused=false;
        }
        if(free)readback.reset(model);
        if(!model.intake.balls.equals(old.intake.balls))throw new AssertionError("layout mismatch");
    }
    boolean ended(){return ticks>=3000||(model.done&&old.done);}
    void advance(){
        if(ended())return;
        if(!model.done){
            model.tick();
            if(free&&model.elapsed/LiveSim.DT>ticks+.5)readback.update(model,ticks+1);
        }
        if(!old.done)old.tick();
        ticks++;
    }
    LiveSim clock(){return model.elapsed>=old.elapsed?model:old;}
    static double[] robot(LiveSim s){return new double[]{s.x,s.y,s.yaw};}
    static double[] preview(Rollout.Leg leg){
        if(leg==null)return new double[0];
        var route=leg.route();
        int n=(int)Math.ceil(route.duration()/.06)+1;
        double[] a=new double[n*3];
        for(int i=0;i<n;i++){
            var p=route.sample(i*.06);
            a[3*i]=p.x();a[3*i+1]=p.y();a[3*i+2]=p.headingRadians();
        }
        return a;
    }
    static String explain(LiveSim s){
        if(s.decision==null)return s.status;
        var text=new StringBuilder();
        for(var f:s.decision.futures())text.append(Display.fmt("#%d → %s  %.2f + %.2f FUEL  %.2f/s   ",
                f.first().id(),f.second()==null?"end":"#"+f.second().id(),f.first().forecast().estimate,
                f.extra(),f.score()));
        return text.toString();
    }
    void exitData(java.util.function.ObjDoubleConsumer<String> number,java.util.function.BiConsumer<String,double[]> poses){
        var e=model.escape;
        var check=model.decision==null?Escape.OFF:e.selected;
        number.accept("CheckedExits",check.exits());
        number.accept("ExitPenaltyS",check.extraSeconds());
        number.accept("RejectedLegs",e.rejected);
        number.accept("ScreenedLegs",e.screened);
        number.accept("RerankedPlans",e.reranked);
        number.accept("EdgePlans",e.wallApproaches);
        number.accept("RecoveryInterruptions",e.interruptions);
        number.accept("Recovering",model.stress.recovering()?1:0);
        number.accept("BaselineRecovering",old.stress.recovering()?1:0);
        number.accept("BaselineDodges",old.stress.avoid.dodges);
        number.accept("Evading",model.stress.avoid.steering!=null?1:0);
        number.accept("BaselineEvading",old.stress.avoid.steering!=null?1:0);
        poses.accept("ExitPath",check.exit()==null?new double[0]:LiveSim.poses(List.of(check.brake(),check.exit())));
    }
    private double[] lastModel,lastBaseline;
    void send(LiveSim.Feed feed){
        model.paused=paused;
        feed.send(model);
        model.paused=false;
        feed.publish("BaselineRobot",robot(old));
        feed.out.getEntry("BaselineCollected").setDouble(old.intake.collected);
        feed.out.getEntry("BaselineTime").setDouble(old.elapsed);
        feed.out.getEntry("BaselineTarget").setDouble(old.chosen);
        if(updated!=null){
            Stress.metrics(model,"",(name,v)->feed.out.getEntry(name).setDouble(v));
            Stress.metrics(old,"Baseline",(name,v)->feed.out.getEntry(name).setDouble(v));
            feed.out.getEntry("BaselineStatus").setString(old.status);
            feed.publish("Tracks",LiveSim.poses(model.observed().balls.values()));
            feed.publish("PredictedOpponents",model.traffic.poses(model.elapsed+.55));
        }
        if(v5)exitData((name,v)->feed.out.getEntry(name).setDouble(v),feed::publish);
        if(free)readback.send(model,(name,v)->feed.out.getEntry(name).setDouble(v),feed::publish);
        feed.out.getEntry("Clock").setDouble(ticks*LiveSim.DT);
        if(clock()!=model){
            double[] a=old.actual().poses(old.elapsed);
            feed.publish("Opponents",a);
            feed.publish("CrossingWest",Arrays.copyOfRange(a,0,3));
            feed.publish("CrossingEast",Arrays.copyOfRange(a,3,6));
        }
        if(lastBaseline!=old.path){
            lastBaseline=old.path;
            feed.publish("BaselineRoute",old.path);
        }
        if(lastModel!=model.path){
            lastModel=model.path;
            feed.publish("Next",preview(model.decision==null?null:model.decision.best().second()));
            feed.out.getEntry("Branches").setString(explain(model));
        }
        feed.nt.flush();
    }
    static void heading(Graphics2D g,LiveSim s,int y,String name,Color color){
        g.setColor(Display.BACK);g.fillRect(0,y,720,34);
        g.setFont(new Font("SansSerif",Font.BOLD,16));g.setColor(color);
        g.drawString(name,14,y+23);
        g.setColor(Display.INK);
        g.drawString(Display.fmt("%d / %d FUEL",s.intake.collected,s.intake.serial),222,y+23);
        g.drawString(s.status,365,y+23);
        g.drawString(Display.fmt("%.2f s",s.elapsed),635,y+23);
    }
    static final int HEIGHT=2*(Display.HEIGHT+34)+40;
    void draw(Graphics graphics,int w,int h){
        var g=(Graphics2D)graphics.create();
        g.scale(w/720.,h/(double)HEIGHT);
        g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING,RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        int row=0;
        for(var s:List.of(model,old)){
            var c=(Graphics2D)g.create(0,row+34,720,Display.HEIGHT);
            c.translate(0,-Display.TOP);
            display.draw(c,s,720,Display.HEIGHT+Display.TOP+Display.BOTTOM);
            c.dispose();
            String label=v5?(s==model?"V5   /   Escape routes":"V4   /   Contact forecast"):v4?(s==model?"V4   /   Contact forecast":"V3   /   Motion memory"):free?(s==model?"V3   /   Motion memory":"V2   /   Static targets"):updated!=null?(s==model?"V2   /   Adaptive":"V1   /   Previous"):(s==model?"World model":"Original selector");
            heading(g,s,row,label,s==model?Display.MINT:Color.ORANGE);
            if(updated!=null){
                g.setColor(new Color(12,20,34,230));g.fillRoundRect(9,row+42,369,23,10,10);
                g.setColor(Display.INK);g.setFont(new Font("SansSerif",Font.BOLD,12));
                if(v5){
                    String detail=s==old?"Previous policy":s.decision==null?"Checking traffic":
                        s.escape.selected.exits()+" exits    •    "+Display.fmt("%.2f s risk",s.escape.selected.extraSeconds());
                    g.drawString(Display.fmt("Dodges  %d    •    Brakes  %d    •    %s",s.stress.avoid.dodges,s.stress.brakes,detail),17,row+58);
                }else g.drawString(Display.fmt("Frame misses  %d    •    Deflections  %d    •    Brakes  %d",
                        s.stress.sensor.lastFrameMisses,s.stress.roller.rejected,s.stress.brakes),17,row+58);
            }
            row+=Display.HEIGHT+34;
        }
        g.setColor(Display.BACK);g.fillRect(0,row,720,40);
        g.setColor(Display.DIM);g.setFont(new Font("SansSerif",Font.BOLD,13));
        g.drawString("SEED "+model.seed,14,row+24);
        String msg=explain(model);
        if(model.decision!=null){
            var f=model.decision.best();
            msg=Display.fmt("Target #%d    •    %.2f expected    •    %s    •    %.2f FUEL/s",f.first().id(),
                    f.first().forecast().estimate,f.second()==null?"Final candidate":"Then #"+f.second().id()+" (tentative)",f.score());
        }else if(ended()&&model.intake.balls.isEmpty()&&old.intake.balls.isEmpty()){
            double lead=old.elapsed-model.elapsed;
            msg=Math.abs(lead)<.001?"Tie":Display.fmt("%s finished %.2f s earlier",lead>0?"World model":"Original selector",Math.abs(lead));
        }
        if(updated!=null && ended()){
            msg=Display.fmt(v5?"Final    •    V5   %d / %d    •    V4   %d / %d    •    %s":v4?"Final    •    V4   %d / %d    •    V3   %d / %d    •    %s":free?"Final    •    V3   %d / %d    •    V2   %d / %d    •    %s":"Final    •    V2   %d / %d    •    V1   %d / %d    •    %s",model.intake.collected,
                model.intake.serial,old.intake.collected,old.intake.serial,ticks>=3000?"Time limit":"Run ended");
        }
        g.drawString(msg,158,row+24);
        g.dispose();
    }

    static void show(String[] args)throws Exception{
        boolean stress=args[0].equals("--stress");
        boolean v5=args[0].equals("--v5");
        boolean v4=v5||args[0].equals("--v4");
        var race=new CompareView(args.length>1?Long.parseLong(args[1]):8107,true,stress,v4||args[0].equals("--free"),v4,v5);
        var feed=new LiveSim.Feed();
        Runtime.getRuntime().addShutdownHook(new Thread(feed::close));
        SwingUtilities.invokeLater(()->{
            var frame=new JFrame(v5?"1086   /   V5 vs V4   ·   Escape routes   ·   Desktop only":v4?"1086   /   V4 vs V3   ·   Forecasts and traffic   ·   Desktop only":race.free?"1086   /   V3 vs V2   ·   Free motion   ·   Desktop only":stress?"1086   /   Uncertain crossings   ·   Desktop only":"1086   /   Model vs original   ·   Desktop only");
            frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
            var fields=new JPanel(){
                protected void paintComponent(Graphics g){race.draw(g,getWidth(),getHeight());}
            };
            int h=Math.min(HEIGHT,Math.max(420,Toolkit.getDefaultToolkit().getScreenSize().height-170));
            fields.setPreferredSize(new Dimension(720*h/HEIGHT,h));
            var run=new JButton("Run");
            var reset=new JButton("Reset");
            var next=new JButton("New field");
            var seed=new JSpinner(new SpinnerNumberModel((int)race.model.seed,0,100000000,1));
            var controls=new JPanel();
            controls.add(run);controls.add(reset);controls.add(next);controls.add(new JLabel("Seed"));controls.add(seed);
            run.addActionListener(e->{
                if(race.ended()){race.reset(race.model.seed);race.paused=false;}
                else race.paused=!race.paused;
            });
            reset.addActionListener(e->{race.reset(race.model.seed);race.paused=true;});
            seed.addChangeListener(e->{race.reset(((Number)seed.getValue()).longValue());race.paused=true;});
            next.addActionListener(e->{seed.setValue(((Number)seed.getValue()).intValue()+1);race.paused=false;});
            frame.add(controls,BorderLayout.NORTH);frame.add(fields);
            frame.pack();frame.setLocation(12,50);frame.setVisible(true);
            new javax.swing.Timer(20,e->{
                if(!race.paused)race.advance();
                race.send(feed);
                run.setText(race.ended()?"Replay":race.paused?"Run":"Pause");
                fields.repaint();
            }).start();
        });
    }
}
