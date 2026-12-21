package frc.robot.kitbot;

import java.awt.*;
import java.awt.geom.*;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.util.Locale;
import javax.imageio.ImageIO;

/** Shared renderer for the live field and headless replay frames. */
final class Display {
    static final int WIDTH=720, HEIGHT=352, TOP=57, BOTTOM=30;
    static final Color BACK=new Color(15,21,32), INK=new Color(239,244,250),
            DIM=new Color(157,177,201), MINT=new Color(73,253,199), GOLD=new Color(255,219,50),
            RED=new Color(246,74,81), BLUE=new Color(22,110,244);
    final BufferedImage field=new BufferedImage(WIDTH*2,HEIGHT*2,BufferedImage.TYPE_INT_RGB);

    Display() throws IOException {
        var image=ImageIO.read(Display.class.getResource("/dashboard/2026-field.png"));
        var g=field.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_INTERPOLATION,RenderingHints.VALUE_INTERPOLATION_BILINEAR);
        g.drawImage(image,0,0,field.getWidth(),field.getHeight(),256,113,3939,1914,null);
        g.setColor(new Color(4,13,28,166));g.fillRect(0,0,field.getWidth(),field.getHeight());g.dispose();
    }
    static String fmt(String f,Object... args){return String.format(Locale.ROOT,f,args);}
    static void stat(Graphics2D g,int x,String key,String value,Color color){
        g.setFont(new Font("SansSerif",Font.BOLD,10));g.setColor(DIM);g.drawString(key,x,18);
        g.setFont(new Font("SansSerif",Font.BOLD,17));g.setColor(color);g.drawString(value,x,41);
    }
    static void robot(Graphics2D g,double x,double y,double angle,Color color,boolean intake){
        var c=(Graphics2D)g.create();c.translate(x,y);c.rotate(angle);
        c.setColor(color);c.fill(new RoundRectangle2D.Double(-.405,-.405,.81,.81,.12,.12));
        c.setStroke(new BasicStroke(.025f));c.setColor(INK);
        c.draw(new RoundRectangle2D.Double(-.405,-.405,.81,.81,.12,.12));
        c.setColor(new Color(11,22,38,215));c.fill(new Rectangle2D.Double(-.30,-.30,.60,.60));
        var arrow=new Path2D.Double();arrow.moveTo(-.15,.18);arrow.lineTo(.22,0);arrow.lineTo(-.15,-.18);
        c.setStroke(new BasicStroke(.07f));c.setColor(INK);c.draw(arrow);
        if(intake){
            c.setColor(MINT);c.fill(new Rectangle2D.Double(.41,-.345,.1,.69));
        }
        c.dispose();
    }
    static void circle(Graphics2D c,double x,double y,double r,Color fill,Color border){
        var disc=new Ellipse2D.Double(x-r,y-r,2*r,2*r);
        if(fill!=null){c.setColor(fill);c.fill(disc);}
        if(border!=null){c.setColor(border);c.draw(disc);}
    }
    void draw(Graphics graphics,LiveSim s,int width,int height){
        var g=(Graphics2D)graphics.create();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING,RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        g.scale(width/(double)WIDTH,height/(double)(HEIGHT+TOP+BOTTOM));
        g.setColor(BACK);g.fillRect(0,0,WIDTH,TOP+HEIGHT+BOTTOM);
        stat(g,14,s.fuel?"FUEL COLLECTED":"MODE",s.fuel?s.intake.collected+" / "+s.intake.serial:"Manual",GOLD);
        stat(g,142,s.paused?"PAUSED":"DECISION",s.status,s.wait>0?GOLD:MINT);
        stat(g,383,"PREDICTED PICKUP",s.action==null||s.action.estimate<0?"—":fmt("%.2f",s.action.estimate),INK);
        stat(g,534,"SPEED",fmt("%.1f m/s",Math.hypot(s.vx,s.vy)),INK);
        stat(g,637,"SIM TIME",fmt("%.1f s",s.elapsed),INK);
        g.drawImage(field,0,TOP,WIDTH,HEIGHT,null);
        g.setColor(DIM);g.setFont(new Font("SansSerif",Font.PLAIN,12));
        g.drawString(fmt("Seed %d      •      %d approaches      •      %d yields      •      %d detours",
                s.seed,s.finished,s.holds,s.detours),14,TOP+HEIGHT+19);
        g.setColor(INK);g.drawString(fmt("Plan #%d    %.1f ms",s.plans,s.ms),565,TOP+HEIGHT+19);
        g.clipRect(0,TOP,WIDTH,HEIGHT);
        g.translate(0,TOP+HEIGHT);g.scale(WIDTH/LiveSim.W,-HEIGHT/LiveSim.H);
        if(!s.free())for(int i=0;i<s.actual().size();i++){
            var p=s.actual().at(i,s.elapsed);
            g.setColor(new Color(255,119,112,130));
            g.setStroke(new BasicStroke(.029f,BasicStroke.CAP_ROUND,BasicStroke.JOIN_ROUND,1,new float[]{.12f,.14f},0));
            g.draw(new Line2D.Double(p.x(),1.09,p.x(),LiveSim.H-1.09));
        }
        g.setStroke(new BasicStroke(.04f));
        for(var b:s.map())
            circle(g,b.centerM().x(),b.centerM().y(),b.radiusM(),new Color(115,52,122,190),new Color(237,142,255));
        double[] a=s.path;
        if(a.length>0){
            var trace=new Path2D.Double();trace.moveTo(a[0],a[1]);
            for(int i=3;i<a.length;i+=3)trace.lineTo(a[i],a[i+1]);
            g.setColor(new Color(6,19,33,200));g.setStroke(new BasicStroke(.14f));g.draw(trace);
            g.setColor(MINT);g.setStroke(new BasicStroke(.068f));g.draw(trace);
        }
        g.setStroke(new BasicStroke(.036f));
        if(!s.fuel||s.chosen>0)circle(g,s.goal.x(),s.goal.y(),.24,null,Color.ORANGE);
        if(s.fuel){
            for(var p:s.intake.balls.values())
                circle(g,p.x(),p.y(),.105,GOLD,new Color(67,43,2));
            if(s.stress!=null){
                g.setStroke(new BasicStroke(.021f));
                for(var p:s.observed().balls.values())circle(g,p.x(),p.y(),.148,null,new Color(110,227,255));
                if(s.temporal())for(var m:s.stress.sensor.memory.values()){
                    var p=m.at(s.elapsed);
                    var q=m.at(s.elapsed+.30);
                    if(p.subtract(q).norm()<.035)continue;
                    g.setColor(MINT);g.setStroke(new BasicStroke(.05f));
                    g.draw(new Line2D.Double(p.x(),p.y(),q.x(),q.y()));
                    g.setStroke(new BasicStroke(.024f));
                    circle(g,q.x(),q.y(),m.radius(s.elapsed+.30),new Color(60,220,175,58),MINT);
                }
                for(int i=0;i<2;i++){
                    var p=s.traffic.at(i,s.elapsed+.55);
                    circle(g,p.x(),p.y(),.43,null,new Color(255,156,151));
                }
            }
            var target=s.observed().balls.get(s.chosen);
            if(target!=null)circle(g,target.x(),target.y(),.20,null,INK);
            double blink=(s.intake.flashUntil-s.elapsed)/.35;
            if(blink>0&&!s.done)for(var p:s.intake.flash)
                circle(g,p.x(),p.y(),.12+.33*(1-blink),null,new Color(85,255,197,(int)Math.min(255,blink*255)));
        }
        var bots=s.actual().poses(s.elapsed);
        for(int i=0;i<bots.length;i+=3)robot(g,bots[i],bots[i+1],bots[i+2],RED,false);
        robot(g,s.x,s.y,s.yaw,BLUE,s.fuel);
        g.dispose();
    }
}
