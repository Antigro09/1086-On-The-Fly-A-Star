package pathplanning.motion;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;
import pathplanning.geometric.Geometry;
import pathplanning.geometric.Geometry.Envelope;
import pathplanning.geometric.Geometry.MapSnapshot;
import pathplanning.geometric.Geometry.Pose;
import pathplanning.geometric.Geometry.Rectangle;
import pathplanning.geometric.SweptCollision;
import pathplanning.motion.MotionPath.Bezier;
import pathplanning.motion.MotionPath.Curve;
import pathplanning.motion.MotionPath.Knot;

/** Bounded offline cubic candidates, with whole-interval disk collision and curvature certificates.
 * Arc lengths are numerical quadrature estimates, not an exact robot trajectory or drivetrain model. */
public final class BezierSmoother {
    private static final double[] TRIMS = {.45, .30, .18, .08, .025};
    private static final int MAX_SEGMENTS = 128, MAX_KNOTS = 1024, MAX_DEPTH = 16, MAX_NODES = 16384;
    private static final double[] GAUSS_X = {0, -.5384693101056831, .5384693101056831, -.9061798459386640, .9061798459386640};
    private static final double[] GAUSS_W = {.5688888888888889, .4786286704993665, .4786286704993665, .2369268850561891, .2369268850561891};
    private BezierSmoother() {}

    /** Radius is the already-computed raw robot disk plus clearance; add no second robot inflation.
     * poll must enforce the caller's monotonic budget/cancellation and its exceptions propagate. */
    public static List<Curve> candidates(List<Geometry.Pose> seed, Geometry.MapSnapshot map,
            double robotRadius, Double startTangentRadians, Runnable poll) {
        List<Curve> output=new ArrayList<>();
        visitCandidates(seed,map,robotRadius,startTangentRadians,poll,output::add);
        return List.copyOf(output);
    }
    /** Delivers each fully certified candidate immediately. This lets the caller profile an incumbent
     * before spending its remaining shared budget on later refinements. Consumer exceptions propagate. */
    public static void visitCandidates(List<Geometry.Pose> seed, Geometry.MapSnapshot map,
            double robotRadius, Double startTangentRadians, Runnable poll, Consumer<Curve> onCertified) {
        if(onCertified==null)throw new IllegalArgumentException("Missing certified candidate consumer");
        validate(seed, map, robotRadius, startTangentRadians, poll);
        List<Pose> points = new ArrayList<>();
        for (Pose p : seed) {
            poll.run();
            if (points.isEmpty() || !samePosition(points.get(points.size()-1), p)) points.add(p);
        }
        if(points.size()>1)points.set(points.size()-1,seed.get(seed.size()-1));
        if (!SweptCollision.safe(map, seed.get(0), seed.get(0), robotRadius, poll)) return;
        for (int i=1;i<points.size();i++) {
            poll.run();
            if (!SweptCollision.safe(map, points.get(i-1), points.get(i), robotRadius, poll)) return;
        }
        if (points.size()==1) {
            if (startTangentRadians!=null) return;
            Pose p=points.get(0);
            onCertified.accept(new Curve(List.of(), List.of(new Knot(0,0,0,p.x(),p.y(),0,0,false)),0,
                    "Stationary geometry; holonomic in-place rotation belongs to the separate profiler"));
            return;
        }
        Double normalizedTangent=startTangentRadians==null?null:wrap(startTangentRadians);
        Set<List<Bezier>> seen = new HashSet<>();
        for (double trim : TRIMS) {
            poll.run();
            Built built=build(points,trim,normalizedTangent);
            addCertified(onCertified,seen,built,map,robotRadius,poll,"C1 cubic corner candidate, trim="+trim,false);
        }
        // A piecewise straight fallback deliberately stops at its actual tangent discontinuities.
        // It is never advertised as a smooth passage through a corner or as globally unavoidable.
        if (normalizedTangent==null || aligned(normalizedTangent, direction(points.get(0),points.get(1)))) {
            addCertified(onCertified,seen,build(points,0,normalizedTangent),map,robotRadius,poll,
                    "Validated piecewise straight fallback; internal tangent discontinuities require stops",false);
        }
    }
    /** Certifies exact caller-supplied cubic control polygons, without seed-corner trimming.
     * Returns null for invalid, disconnected, nonregular, unsafe or over-capacity candidate geometry.
     * Invalid map/radius arguments and poll exceptions retain the existing explicit exception contract.
     * True directional join discontinuities require stops; this entry point does not promise C1 joins
     * unless the caller supplied equal incoming/outgoing derivative vectors. */
    public static Curve certify(List<Bezier> segments, MapSnapshot map, double radius, Runnable poll) {
        return certify(segments,map,radius,poll,false);
    }
    static Curve certify(List<Bezier> segments, MapSnapshot map, double radius, Runnable poll, boolean timed) {
        validate(List.of(new Pose(0,0,0)),map,radius,null,poll);
        if(segments==null || segments.isEmpty() || segments.size()>MAX_SEGMENTS)return null;
        List<Bezier> controls=new ArrayList<>(segments.size());Set<Integer> stops=new HashSet<>();Bezier previous=null;
        for(Bezier b:segments) {
            poll.run();
            if(b==null)return null;
            for(Pose p:new Pose[]{b.p0(),b.p1(),b.p2(),b.p3()})
                if(p==null || !finite(p.x(),p.y(),p.headingRadians()) || Math.abs(p.x())>10000 || Math.abs(p.y())>10000)return null;
            Pose began=b.derivative(0),ended=b.derivative(1);
            if(!finite(norm(began),norm(ended)) || norm(began)==0 || norm(ended)==0)return null;
            if(previous!=null) {
                if(!samePosition(previous.p3(),b.p0()))return null;
                double incoming=directionVector(previous.derivative(1)),outgoing=directionVector(began);
                double roundoff=64*Math.max(Math.ulp(1.0),Math.max(Math.ulp(incoming),Math.ulp(outgoing)));
                if(Math.abs(wrap(outgoing-incoming))>roundoff)stops.add(controls.size()-1);
            }
            if(!SweptCollision.safe(map,b.p0(),b.p0(),radius,poll) || !SweptCollision.safe(map,b.p3(),b.p3(),radius,poll))return null;
            controls.add(b);previous=b;
        }
        Curve[] certified=new Curve[1];
        addCertified(value->certified[0]=value,new HashSet<>(),new Built(List.copyOf(controls),Set.copyOf(stops)),
                map,radius,poll,"Exact supplied cubic controls; directional join stops detected with an ulp roundoff guard",timed);
        return certified[0];
    }
    /** Rechecks the supplied controls, not earlier seed geometry or a cached certificate.
     * Useful after coordinate conversion. Caller may add a numerical conversion guard to radius;
     * this method adds no second robot footprint inflation and never changes the supplied profile. */
    public static boolean revalidate(Curve curve, MapSnapshot map, double radius, Runnable poll) {
        if(curve==null || curve.segments().size()>MAX_SEGMENTS || curve.knots().size()>MAX_KNOTS ||
                !finite(curve.lengthM()) || curve.lengthM()<0)return false;
        if(curve.segments().isEmpty()) {
            if(curve.lengthM()!=0 || curve.knots().size()!=1)return false;
            Knot knot=curve.knots().get(0);
            if(knot==null || knot.distanceM()!=0 || !finite(knot.x(),knot.y()))return false;
            Pose point=new Pose(knot.x(),knot.y(),0);
            validate(List.of(point),map,radius,null,poll);
            return SweptCollision.safe(map,point,point,radius,poll);
        }
        Pose previous=null;
        for(Bezier b:curve.segments()) {
            if(b==null)return false;
            for(Pose p:new Pose[]{b.p0(),b.p1(),b.p2(),b.p3()})
                if(p==null || !finite(p.x(),p.y(),p.headingRadians()) || Math.abs(p.x())>10000 || Math.abs(p.y())>10000)return false;
            if(previous!=null && !samePosition(previous,b.p0()))return false;
            previous=b.p3();
        }
        Pose start=curve.segments().get(0).p0(),end=curve.segments().get(curve.segments().size()-1).p3();
        validate(List.of(start,end),map,radius,null,poll);
        Certificate certificate=new Certificate(map,radius,poll);
        Pose derivative=curve.segments().get(0).derivative(0);
        if(!finite(norm(derivative)) || norm(derivative)==0)return false;
        certificate.knots.add(new Knot(0,0,0,start.x(),start.y(),directionVector(derivative),0,false));
        for(int i=0;i<curve.segments().size();i++) {
            poll.run();
            if(!certificate.interval(curve.segments().get(i),i,0,1,0))return false;
        }
        return true;
    }
    /** A uniform straight cubic needs just one capsule certificate. It is still
     * timed using its true controls, with internal timing points for accel and brake. */
    static Curve direct(List<Pose> seed,MapSnapshot map,double radius,Double tangent,Runnable poll) {
        if(seed.size()<2 || seed.size()>3)return null;
        Pose a=seed.get(0),b=seed.get(seed.size()-1);
        if(seed.size()==3 && !samePosition(b,seed.get(1)))return null;
        double length=distance(a,b),angle=direction(a,b);
        if(length<.04 || tangent!=null && Math.abs(wrap(tangent-angle))>1e-10)return null;
        validate(seed,map,radius,tangent,poll);
        Bezier c=new Bezier(a,along(a,b,1.0/3),along(a,b,2.0/3),b);
        double pad=Math.max(pointSegmentDistance(c.p1(),a,b),pointSegmentDistance(c.p2(),a,b));
        if(!SweptCollision.safe(map,a,b,radius+pad+1e-10,poll))return null;
        double k=curvatureBound(c);
        if(k>1e-10)return null;
        return new Curve(List.of(c),List.of(new Knot(0,0,0,a.x(),a.y(),angle,0,false),
                new Knot(length,0,1,b.x(),b.y(),angle,k,false)),length,"Direct uniform cubic with swept disk");
    }

    private static void validate(List<Pose> seed, MapSnapshot m, double radius, Double tangent, Runnable poll) {
        if(seed==null || seed.isEmpty() || seed.size()>4096 || m==null || poll==null || !finite(radius) || radius<0 || radius>1000 || tangent!=null&&!finite(tangent))
            throw new IllegalArgumentException("Invalid smoother input, footprint radius, tangent or seed size");
        if(!finite(m.width(),m.height(),m.cellSize()) || m.width()<=0 || m.height()<=0 || m.width()>1000 || m.height()>1000 || m.cellSize()<.001 || m.columns()<=0 || m.rows()<=0 ||
            (long)m.columns()*m.rows()>1_000_000 || m.occupancySize()!=(long)m.columns()*m.rows() || m.columns()!=Math.ceil(m.width()/m.cellSize()) || m.rows()!=Math.ceil(m.height()/m.cellSize()) || m.dynamic()==null || m.dynamic().size()>4096)
            throw new IllegalArgumentException("Invalid immutable occupancy snapshot");
        Set<String> ids=new HashSet<>();
        for(Envelope e:m.dynamic()) {
            poll.run();
            if(e==null || e.objectId()==null || e.objectId().isBlank() || !ids.add(e.objectId()) || e.bounds()==null || e.observationAgeMicros() < -1)
                throw new IllegalArgumentException("Invalid obstacle identity/age");
            Rectangle r=e.bounds();
            if(!finite(r.minX(),r.minY(),r.maxX(),r.maxY()) || Math.abs(r.minX())>10000 || Math.abs(r.minY())>10000 || Math.abs(r.maxX())>10000 || Math.abs(r.maxY())>10000 || r.minX()>=r.maxX() || r.minY()>=r.maxY())
                throw new IllegalArgumentException("Invalid raw obstacle envelope");
        }
        for(Pose p:seed) {
            poll.run();
            if(p==null || !finite(p.x(),p.y(),p.headingRadians()) || p.x()<0 || p.y()<0 || p.x()>m.width() || p.y()>m.height())
                throw new IllegalArgumentException("Invalid or out-of-bounds seed pose");
        }
    }
    private record Built(List<Bezier> segments, Set<Integer> stops) {}
    private static Built build(List<Pose> p,double trim,Double tangent) {
        int count=p.size();
        Pose[] entry=new Pose[count],exit=new Pose[count]; double[] trimLength=new double[count],handle=new double[count];
        boolean[] rounded=new boolean[count]; double[] edgeLength=new double[count-1],angle=new double[count-1];
        for(int i=0;i<count-1;i++){edgeLength[i]=distance(p.get(i),p.get(i+1));angle[i]=direction(p.get(i),p.get(i+1));}
        for(int i=0;i<count;i++) {entry[i]=p.get(i);exit[i]=p.get(i);}
        for(int i=1;i<count-1;i++) {
            double turn=Math.abs(wrap(angle[i]-angle[i-1]));
            if(trim>0 && turn>0 && turn<Math.PI-1e-5) {
                rounded[i]=true;trimLength[i]=trim*Math.min(edgeLength[i-1],edgeLength[i]);
                entry[i]=offset(p.get(i),angle[i-1],-trimLength[i]);exit[i]=offset(p.get(i),angle[i],trimLength[i]);
            }
        }
        double[] gap=new double[count-1];for(int i=0;i<count-1;i++)gap[i]=distance(exit[i],entry[i+1]);
        for(int i=1;i<count-1;i++) {
            double cap=.32*Math.min(gap[i-1],gap[i]);
            if(rounded[i]) {
                double turn=Math.abs(wrap(angle[i]-angle[i-1]));
                double circularHandle=(4.0/3)*trimLength[i]*Math.tan(turn/4)/Math.tan(turn/2);
                handle[i]=Math.min(cap,circularHandle);
            } else handle[i]=cap;
        }
        List<Bezier> segments=new ArrayList<>();Set<Integer> stops=new HashSet<>();
        for(int i=0;i<count-1;i++) {
            if(gap[i]<=0 || !finite(gap[i]))return null;
            double firstHandle=i==0 ? (tangent==null||aligned(tangent,angle[0])?gap[i]/3:Math.min(trim==0?1.0/3:trim,1.0/3)*gap[i]) : handle[i];
            double endHandle=i+1==count-1?gap[i]/3:handle[i+1];
            double firstAngle=i==0&&tangent!=null?tangent:angle[i];
            segments.add(new Bezier(exit[i],(i==0&&tangent!=null?offset(exit[i],firstAngle,firstHandle):along(exit[i],entry[i+1],firstHandle/gap[i])),along(entry[i+1],exit[i],endHandle/gap[i]),entry[i+1]));
            if(i+1<count-1) {
                if(rounded[i+1])segments.add(new Bezier(entry[i+1],offset(entry[i+1],angle[i],handle[i+1]),offset(exit[i+1],angle[i+1],-handle[i+1]),exit[i+1]));
                else if(Math.abs(wrap(angle[i+1]-angle[i]))>0)stops.add(segments.size()-1);
            }
            if(segments.size()>MAX_SEGMENTS)return null;
        }
        if(tangent!=null && !aligned(tangent,directionVector(segments.get(0).derivative(0))))return null;
        return new Built(List.copyOf(segments),Set.copyOf(stops));
    }
    private static void addCertified(Consumer<Curve> onCertified, Set<List<Bezier>> seen, Built built,
            MapSnapshot map,double radius,Runnable poll,String detail,boolean timed) {
        if(built==null || built.segments().isEmpty() || !seen.add(built.segments()))return;
        Certificate certificate=new Certificate(map,radius,poll);
        if(timed) certificate.controls=built.segments();
        Bezier first=built.segments().get(0);Pose start=first.p0(),d=first.derivative(0);
        if(norm(d)==0 || !finite(norm(d)))return;
        certificate.knots.add(new Knot(0,0,0,start.x(),start.y(),directionVector(d),0,false));
        for(int i=0;i<built.segments().size();i++) {
            poll.run();
            if(!certificate.interval(built.segments().get(i),i,0,1,0))return;
            if(built.stops().contains(i)) {
                int last=certificate.knots.size()-1;Knot k=certificate.knots.get(last);
                certificate.knots.set(last,new Knot(k.distanceM(),k.segment(),k.u(),k.x(),k.y(),k.tangentRadians(),k.curvatureBound(),true));
            }
        }
        onCertified.accept(new Curve(built.segments(),certificate.knots,certificate.length,
                detail+"; numerical arc length error <= "+certificate.arcErrorBound+" m from summed chord/control-polygon brackets; conservative interval curvature and swept disk"));
    }
    private static final class Certificate {
        final MapSnapshot map;final double radius;final Runnable poll;final List<Knot> knots=new ArrayList<>();int nodes;double length,arcErrorBound;
        List<Bezier> controls;
        Certificate(MapSnapshot map,double radius,Runnable poll){this.map=map;this.radius=radius;this.poll=poll;}
        // Only endpoints enter swept collision checks. Pass the two inner
        // controls as coordinates so every split needs just one shared midpoint.
        boolean interval(Bezier c,int segment,double u0,double u1,int depth) {
            return interval(c.p0(),c.p1().x(),c.p1().y(),c.p2().x(),c.p2().y(),c.p3(),segment,u0,u1,depth);
        }
        private boolean interval(Pose a,double bx,double by,double cx,double cy,Pose d,
                                 int segment,double u0,double u1,int depth) {
            poll.run();
            if(++nodes>MAX_NODES || knots.size()>=MAX_KNOTS)return false;
            double chord=distance(a,d);
            double polygon=Math.hypot(bx-a.x(),by-a.y())+Math.hypot(cx-bx,cy-by)+Math.hypot(d.x()-cx,d.y()-cy);
            if (polygon<=.15 && polygon-chord<=1e-5) {
                // The control hull fits in a capsule around the chord enlarged by
                // the greatest distance of either interior control to the chord.
                double deviation=Math.max(pointSegmentDistance(bx,by,a,d),pointSegmentDistance(cx,cy,a,d));
                double guard=deviation==0 ? 0 : deviation+32*Math.ulp(Math.max(1,Math.max(norm(a),norm(d))));
                if (SweptCollision.safe(map,a,d,radius+guard,poll)) {
                    double bound=curvatureBound(a.x(),a.y(),bx,by,cx,cy,d.x(),d.y());
                    derivatives.set(a,bx,by,cx,cy,d);
                    double sampled=Math.max(derivatives.curvature(0),
                            Math.max(derivatives.curvature(.5),derivatives.curvature(1)));
                    if(finite(bound,sampled) && bound<=Math.max(sampled*1.5,sampled+.02)) {
                        // A timed spline integrates the original control polygon directly
                        // in its certified intervals. Avoid building a second set of knots.
                        double estimate=controls==null ? derivatives.arcLength(chord,polygon)
                                : TimeParameterizer.arcLength(controls.get(segment),u0,u1,poll);
                        double next=length+estimate;
                        if(!finite(estimate,next) || estimate<=0 || next<=length)return false;
                        double dx=derivatives.vx(1),dy=derivatives.vy(1), speed=Math.hypot(dx,dy);
                        if(speed==0 || !finite(speed))return false;
                        length=next;
                        arcErrorBound+=Math.max(Math.abs(estimate-chord),Math.abs(polygon-estimate))+32*Math.ulp(polygon);
                        knots.add(new Knot(next,segment,u1,d.x(),d.y(),Math.atan2(dy,dx),bound,false));
                        return true;
                    }
                }
            }
            if(depth>=MAX_DEPTH)return false;
            double abx=(a.x()+bx)/2,aby=(a.y()+by)/2,bcx=(bx+cx)/2,bcy=(by+cy)/2;
            double cdx=(cx+d.x())/2,cdy=(cy+d.y())/2;
            double lx=(abx+bcx)/2,ly=(aby+bcy)/2,rx=(bcx+cdx)/2,ry=(bcy+cdy)/2;
            Pose middle=new Pose((lx+rx)/2,(ly+ry)/2,0);
            double mid=(u0+u1)/2;
            return interval(a,abx,aby,lx,ly,middle,segment,u0,mid,depth+1)
                    && interval(middle,rx,ry,cdx,cdy,d,segment,mid,u1,depth+1);
        }
        // Scratch for one leaf only, never retained by the result or across calls.
        private final Derivatives derivatives=new Derivatives();
    }
    private static final class Derivatives {
        double dx0,dx1,dx2,dy0,dy1,dy2,ax0,ax1,ay0,ay1;
        void set(Pose a,double bx,double by,double cx,double cy,Pose d) {
            dx0=bx-a.x(); dx1=cx-bx; dx2=d.x()-cx;
            dy0=by-a.y(); dy1=cy-by; dy2=d.y()-cy;
            ax0=cx-2*bx+a.x(); ax1=d.x()-2*cx+bx;
            ay0=cy-2*by+a.y(); ay1=d.y()-2*cy+by;
        }
        double vx(double u) { double v=1-u; return 3*(v*v*dx0+2*v*u*dx1+u*u*dx2); }
        double vy(double u) { double v=1-u; return 3*(v*v*dy0+2*v*u*dy1+u*u*dy2); }
        double curvature(double u) {
            double x=vx(u),y=vy(u),speed=Math.hypot(x,y);
            if(speed==0)return Double.POSITIVE_INFINITY;
            double ax=6*((1-u)*ax0+u*ax1),ay=6*((1-u)*ay0+u*ay1);
            return Math.abs(x*ay-y*ax)/(speed*speed*speed);
        }
        double arcLength(double chord,double polygon) {
            double sum=0;
            for(int i=0;i<GAUSS_X.length;i++) {
                double u=(GAUSS_X[i]+1)/2;
                sum+=GAUSS_W[i]*Math.hypot(vx(u),vy(u));
            }
            return Math.max(chord,Math.min(polygon,sum/2));
        }
    }
    /** Analytic conservative bound on the complete cubic interval, not sampled curvature. */
    static double curvatureBound(Bezier c) {
        return curvatureBound(c.p0().x(),c.p0().y(),c.p1().x(),c.p1().y(),
                c.p2().x(),c.p2().y(),c.p3().x(),c.p3().y());
    }
    static double curvatureBound(double p0x,double p0y,double p1x,double p1y,
            double p2x,double p2y,double p3x,double p3y) {
        // Keep the derivative control hull in primitive scalars. This is the
        // dominant inner loop on the embedded JVM, which may not scalarize arrays.
        double x0=3*(p1x-p0x),y0=3*(p1y-p0y);
        double x1=3*(p2x-p1x),y1=3*(p2y-p1y);
        double x2=3*(p3x-p2x),y2=3*(p3y-p2y);
        double ax=6*(p2x-2*p1x+p0x),ay=6*(p2y-2*p1y+p0y);
        double bx=6*(p3x-2*p2x+p1x),by=6*(p3y-2*p2y+p1y);
        double maxSpeed=Math.max(Math.hypot(x0,y0),Math.max(Math.hypot(x1,y1),Math.hypot(x2,y2)));
        double maxAcceleration=Math.max(Math.hypot(ax,ay),Math.hypot(bx,by));
        double cross=Math.max(crossBound(x0,y0,ax,ay,bx,by),Math.max(crossBound(x1,y1,ax,ay,bx,by),
                crossBound(x2,y2,ax,ay,bx,by)));
        double lower=hullMinimumNorm(x0,y0,x1,y1,x2,y2)-64*Math.ulp(maxSpeed)-maxSpeed*1e-14;
        if(!Double.isFinite(lower) || lower<=0)return Double.POSITIVE_INFINITY;
        double upper=cross+16*Math.ulp(cross)+1e-14*maxSpeed*maxAcceleration;
        double result=upper/(lower*lower*lower);
        return Double.isFinite(result)?result:Double.POSITIVE_INFINITY;
    }
    private static double crossBound(double x,double y,double ax,double ay,double bx,double by) {
        return Math.max(Math.abs(x*ay-y*ax),Math.abs(x*by-y*bx));
    }
    private static double hullMinimumNorm(double x0,double y0,double x1,double y1,double x2,double y2) {
        double triangle=(x1-x0)*(y2-y0)-(y1-y0)*(x2-x0);
        if(triangle!=0) {
            double a=(y1-y0)*x0-(x1-x0)*y0,b=(y2-y1)*x1-(x2-x1)*y1,c=(y0-y2)*x2-(x0-x2)*y2;
            if(a>=0&&b>=0&&c>=0 || a<=0&&b<=0&&c<=0)return 0;
        }
        return Math.min(edgeNorm(x0,y0,x1,y1),Math.min(edgeNorm(x1,y1,x2,y2),edgeNorm(x2,y2,x0,y0)));
    }
    private static double edgeNorm(double x,double y,double u,double v) {
        double dx=u-x,dy=v-y,square=dx*dx+dy*dy;
        double t=square==0?0:Math.max(0,Math.min(1,(-x*dx-y*dy)/square));
        return Math.hypot(x+t*dx,y+t*dy);
    }
    private static Pose along(Pose a,Pose b,double fraction){return new Pose(a.x()+(b.x()-a.x())*fraction,a.y()+(b.y()-a.y())*fraction,0);}
    private static Pose offset(Pose p,double direction,double distance){return new Pose(p.x()+Math.cos(direction)*distance,p.y()+Math.sin(direction)*distance,0);}
    private static double pointSegmentDistance(Pose p,Pose a,Pose b) {
        return pointSegmentDistance(p.x(),p.y(),a,b);
    }
    private static double pointSegmentDistance(double px,double py,Pose a,Pose b) {
        double dx=b.x()-a.x(),dy=b.y()-a.y(),square=dx*dx+dy*dy;
        double t=square==0?0:Math.max(0,Math.min(1,((px-a.x())*dx+(py-a.y())*dy)/square));
        return Math.hypot(px-a.x()-t*dx,py-a.y()-t*dy);
    }
    private static double distance(Pose a,Pose b){return Math.hypot(b.x()-a.x(),b.y()-a.y());}
    private static double norm(Pose p){return Math.hypot(p.x(),p.y());}
    private static double direction(Pose a,Pose b){return Math.atan2(b.y()-a.y(),b.x()-a.x());}
    private static double directionVector(Pose p){return Math.atan2(p.y(),p.x());}
    private static boolean aligned(double a,double b){return Math.abs(wrap(a-b))<=1e-8;}
    private static double wrap(double angle){return Math.atan2(Math.sin(angle),Math.cos(angle));}
    private static boolean samePosition(Pose a,Pose b){return a.x()==b.x()&&a.y()==b.y();}
    private static boolean finite(double x){return Double.isFinite(x);}
    private static boolean finite(double x,double y){return Double.isFinite(x) && Double.isFinite(y);}
    private static boolean finite(double... values){for(double v:values)if(!Double.isFinite(v))return false;return true;}
}
