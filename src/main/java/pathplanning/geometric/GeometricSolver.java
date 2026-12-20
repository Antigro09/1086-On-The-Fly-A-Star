package pathplanning.geometric;

import java.util.*;
import java.util.function.LongSupplier;
import java.util.function.IntConsumer;
import pathplanning.geometric.Geometry.*;

/** Bounded holonomic A*: geometric proposals only, with no following or task completion authority. */
public final class GeometricSolver {
    private final LongSupplier nanoTime;
    public GeometricSolver() { this(System::nanoTime); }
    private final IntConsumer expandedCell;
    public GeometricSolver(LongSupplier nanoTime) { this(nanoTime, null); }

    /** Optional desktop trace, in actual expansion order. No trace allocation by default. */
    public GeometricSolver(LongSupplier nanoTime, IntConsumer expandedCell) {
        this.nanoTime = Objects.requireNonNull(nanoTime);
        this.expandedCell = expandedCell;
    }
    public Output plan(Input input, Cancellation cancellation) {
        long began=nanoTime.getAsLong();
        Run run=new Run(began,input,cancellation == null ? () -> false : cancellation);
        try {
            String invalid=validate(input);
            if (invalid != null) return run.fail(Status.INVALID_INPUT,invalid);
            run.poll();
            double radius=input.footprint().enclosingRadius();
            if (!SweptCollision.safe(input.map(),input.start(),input.start(),radius,run::poll))
                return run.fail(Status.UNSAFE_START,"Start footprint crosses occupancy or field boundary");
            if (!SweptCollision.safe(input.map(),input.goal(),input.goal(),radius + input.constraints().positionTolerance(),run::poll))
                return run.fail(Status.UNSAFE_GOAL,"Goal footprint or complete tolerance region is unsafe");
            List<Pose> path=search(run,radius);
            if (path == null) return run.fail(Status.NO_PATH,"No validated path in discretized search graph");
            if (!validatePath(input.map(),path,radius,run::poll)) return run.fail(Status.COLLISION_VALIDATION_FAILED,"Reconstruction failed collision check");
            if (input.simplify()) path=simplify(input.map(),path,radius,run::poll);
            if (!validatePath(input.map(),path,radius,run::poll)) return run.fail(Status.COLLISION_VALIDATION_FAILED,"Simplification failed collision check");
            run.poll();
            return new Output(Status.SUCCESS,path,run.elapsed(),run.expanded,"Geometric path; requires independent execution guard and time parameterization");
        } catch (Stopped stop) { return run.fail(stop.status,stop.getMessage()); }
    }
    public static String validate(Input i) {
        if (i==null || i.start()==null || i.goal()==null || i.map()==null || i.footprint()==null || i.constraints()==null || i.budget()==null) return "Missing input";
        if (!finite(i.start().x(),i.start().y(),i.start().headingRadians(),i.goal().x(),i.goal().y(),i.goal().headingRadians())) return "Non-finite pose";
        Footprint f=i.footprint(); Constraints c=i.constraints(); MapSnapshot m=i.map(); Budget b=i.budget();
        if (!finite(f.lengthMeters(),f.widthMeters(),f.clearanceMeters(),f.enclosingRadius()) || f.lengthMeters()<=0 || f.widthMeters()<=0 || f.clearanceMeters()<0) return "Invalid raw footprint";
        if (!finite(c.maxSpeed(),c.maxAcceleration(),c.maxAngularSpeed(),c.startSpeed(),c.endSpeed(),c.positionTolerance(),c.headingToleranceRadians()) ||
            c.maxSpeed()<=0 || c.maxAcceleration()<=0 || c.maxAngularSpeed()<=0 || c.startSpeed()<0 || c.endSpeed()<0 ||
            c.startSpeed()>c.maxSpeed() || c.endSpeed()>c.maxSpeed() || c.positionTolerance()<0 || c.headingToleranceRadians()<0 || c.headingToleranceRadians()>Math.PI) return "Invalid constraints";
        if (b.timeoutNanos()<=0 || b.timeoutNanos()>5_000_000_000L || b.maxExpanded()<=0 || b.maxExpanded()>1_000_000 ||
            b.maxQueueEntries()<=0 || b.maxQueueEntries()>1_000_000 || b.maxCells()<=0 || b.maxCells()>1_000_000) return "Invalid or excessive search budget";
        if (!finite(m.width(),m.height(),m.cellSize()) || m.width()<=0 || m.height()<=0 || m.width()>1000 || m.height()>1000 || m.cellSize()<0.001 ||
            m.columns()<=0 || m.rows()<=0 || (long)m.columns()*m.rows()>b.maxCells() || m.occupancySize()!=(long)m.columns()*m.rows() ||
            m.columns()!=Math.ceil(m.width()/m.cellSize()) || m.rows()!=Math.ceil(m.height()/m.cellSize()) || m.dynamic()==null || m.dynamic().size()>4096) return "Invalid map dimensions, cells or obstacle count";
        Set<String> ids=new HashSet<>();
        for (Envelope e:m.dynamic()) {
            if (e==null || e.objectId()==null || e.objectId().isBlank() || !ids.add(e.objectId()) || e.bounds()==null || e.observationAgeMicros() < -1) return "Invalid or duplicate obstacle identity/age";
            Rectangle r=e.bounds();
            if (!finite(r.minX(),r.minY(),r.maxX(),r.maxY()) || Math.abs(r.minX())>10000 || Math.abs(r.minY())>10000 ||
                Math.abs(r.maxX())>10000 || Math.abs(r.maxY())>10000 || r.maxX()<=r.minX() || r.maxY()<=r.minY()) return "Invalid or uncomputable obstacle envelope";
        }
        return null;
    }
    private static boolean finite(double... values) { for(double value:values) if(!Double.isFinite(value)) return false; return true; }
    private List<Pose> search(Run run,double radius) {
        Input i=run.input; MapSnapshot map=i.map(); Pose start=i.start(),goal=i.goal();
        if (SweptCollision.safe(map,start,goal,radius,run::poll)) return endpointPath(start,goal);
        int count=map.occupancySize();
        Workspace work=WORK.get();
        if (work==null || work.busy || work.slot.length<count) {
            Workspace next=new Workspace(count);
            // Retain only small field-sized arrays, and never alias nested observers.
            if (count<=40_000 && (work==null || !work.busy)) WORK.set(next);
            work=next;
        }
        work.busy=true;
        try {
            work.begin(map);
            return explore(work,run,radius,start,goal,map);
        } finally {
            work.busy=false;
        }
    }
    private List<Pose> explore(Workspace w,Run run,double radius,Pose start,Pose goal,MapSnapshot map) {
        final int columns=map.columns(),rows=map.rows();
        final Runnable pulse=run::pulse;
        int sx=(int)Math.floor(start.x()/map.cellSize()),sy=(int)Math.floor(start.y()/map.cellSize());
        for(int y=Math.max(0,sy-1);y<=Math.min(rows-1,sy+1);y++) for(int x=Math.max(0,sx-1);x<=Math.min(columns-1,sx+1);x++) {
            int index=y*columns+x;
            Pose p=w.point(map,index,x,y);
            if(SweptCollision.safe(map,start,p,radius,pulse)) {
                double cost=distance(start,p);
                w.offer(run,index,-1,cost,distance(p,goal));
            }
        }
        while(w.size>0) {
            run.poll();
            if(run.expanded>=run.input.budget().maxExpanded()) throw new Stopped(Status.RESOURCE_LIMIT,"Expansion budget exceeded");
            int index=w.remove();
            run.expanded++;
            if (expandedCell != null) expandedCell.accept(index);
            int x=index%columns,y=index/columns;
            Pose p=w.point(map,index,x,y);
            if(SweptCollision.safe(map,p,goal,radius,pulse)) {
                List<Pose> reversed=new ArrayList<>(); int at=index;
                while(at>=0) { run.pulse(); reversed.add(center(map,at%columns,at/columns,start.headingRadians())); at=w.parent[at]; }
                Collections.reverse(reversed); List<Pose> path=new ArrayList<>(); path.add(start); path.addAll(reversed);
                appendGoal(path,goal); return path;
            }
            for(int dy=-1;dy<=1;dy++) for(int dx=-1;dx<=1;dx++) {
                if(dx==0 && dy==0) continue; int nx=x+dx,ny=y+dy;
                if(nx<0 || ny<0 || nx>=columns || ny>=rows) continue;
                int next=ny*columns+nx;
                if(w.slot[next]<0 || map.occupied(nx,ny)) continue;
                Pose q=w.point(map,next,nx,ny); double candidate=w.cost[index]+w.step(p,q,dx,dy,index,columns);
                if((w.slot[next]>0 && candidate>=w.cost[next]) || !SweptCollision.safe(map,p,q,radius,pulse)) continue;
                double h=w.slot[next]==0 || w.heuristic==null ? distance(q,goal) : w.heuristic[next];
                w.offer(run,next,index,candidate,h);
            }
        }
        return null;
    }

    // A 1-based indexed heap has one entry per open cell. No stale duplicate
    // entries or boxed node objects. Only coordinates and diagonal lengths persist between
    // solves. All occupancy, scores, parents and visited flags are request-local.
    private static final ThreadLocal<Workspace> WORK=new ThreadLocal<>();
    private static final class Workspace {
        final int[] slot,parent,heap;
        final double[] cost,score,heuristic,diagonal;
        final Pose[] centers;
        boolean busy;
        double width,height,cell;
        int size;
        Workspace(int n) {
            slot=new int[n]; parent=new int[n]; heap=new int[n+1];
            cost=new double[n]; score=new double[n];
            heuristic=n<=40_000?new double[n]:null;
            centers=n<=40_000?new Pose[n]:null;
            diagonal=centers==null?null:new double[n];
        }
        void begin(MapSnapshot m) {
            size=0;Arrays.fill(slot,0,m.occupancySize(),0);
            if(centers!=null && (width!=m.width() || height!=m.height() || cell!=m.cellSize())) {
                Arrays.fill(centers,null);
                Arrays.fill(diagonal,0);
                width=m.width();height=m.height();cell=m.cellSize();
            }
        }
        Pose point(MapSnapshot m,int index,int x,int y) {
            if(centers==null) return center(m,x,y,0);
            Pose p=centers[index];
            if(p==null) centers[index]=p=center(m,x,y,0);
            return p;
        }
        // Both diagonals of one cell rectangle have identical length. Cache
        // hypot of the actual rounded centers, including clipped last cells.
        double step(Pose p,Pose q,int dx,int dy,int index,int columns) {
            if (dx==0) return Math.abs(p.y()-q.y());
            if (dy==0) return Math.abs(p.x()-q.x());
            if (diagonal==null) return distance(p,q);
            int lowerLeft=index+(dx<0?-1:0)+(dy<0?-columns:0);
            double d=diagonal[lowerLeft];
            if(d==0) diagonal[lowerLeft]=d=distance(p,q);
            return d;
        }
        boolean before(int a,int b) { return score[a]<score[b] || (score[a]==score[b] && a<b); }
        void put(int i,int id) { heap[i]=id;slot[id]=i; }
        void offer(Run run,int id,int previous,double g,double h) {
            int i=slot[id];
            if(i==0) {
                if(size>=run.input.budget().maxQueueEntries()) throw new Stopped(Status.RESOURCE_LIMIT,"Queue budget exceeded");
                i=++size;
            }
            cost[id]=g;score[id]=g+h;parent[id]=previous;
            if(heuristic!=null)heuristic[id]=h;
            while(i>1 && before(id,heap[i/2])) { put(i,heap[i/2]);i/=2; }
            put(i,id);
        }
        int remove() {
            int id=heap[1],last=heap[size--];
            slot[id]=-1;
            if(size>0) {
                int i=1;
                while(i*2<=size) {
                    int child=i*2;
                    if(child<size && before(heap[child+1],heap[child])) child++;
                    if(before(last,heap[child])) break;
                    put(i,heap[child]);i=child;
                }
                put(i,last);
            }
            return id;
        }
    }
    private static Pose center(MapSnapshot map,int x,int y,double heading) {
        return new Pose(Math.min(map.width(),(x+0.5)*map.cellSize()),Math.min(map.height(),(y+0.5)*map.cellSize()),heading);
    }
    private static List<Pose> endpointPath(Pose start,Pose goal) { List<Pose> list=new ArrayList<>(); list.add(start); appendGoal(list,goal); return list; }
    private static void appendGoal(List<Pose> path,Pose goal) {
        Pose last=path.get(path.size()-1);
        if(distance(last,goal)>0) path.add(new Pose(goal.x(),goal.y(),last.headingRadians()));
        last=path.get(path.size()-1);
        if(!last.equals(goal)) path.add(goal);
    }
    private static double distance(Pose a,Pose b) { return Math.hypot(a.x()-b.x(),a.y()-b.y()); }
    public static boolean validatePath(MapSnapshot map,List<Pose> poses,double radius,Runnable poll) {
        if(poses.isEmpty()) return false;
        for(int at=0;at<poses.size();at++) {
            Pose p=poses.get(at); if(!finite(p.x(),p.y(),p.headingRadians())) return false;
            if(!SweptCollision.safe(map,at==0?p:poses.get(at-1),p,radius,poll)) return false;
        }
        return true;
    }
    public static List<Pose> simplify(MapSnapshot map,List<Pose> path,double radius,Runnable poll) {
        List<Pose> output=new ArrayList<>(); int at=0; output.add(path.get(0));
        while(at<path.size()-1) {
            int next=at+1;
            for(int candidate=path.size()-1;candidate>at+1;candidate--) {
                poll.run();
                // Preserve deliberate final in-place rotation and holonomic heading.
                if(path.get(at).headingRadians()==path.get(candidate).headingRadians() && SweptCollision.safe(map,path.get(at),path.get(candidate),radius,poll)) { next=candidate; break; }
            }
            output.add(path.get(next)); at=next;
        }
        return List.copyOf(output);
    }
    private static final class Stopped extends RuntimeException {
        private static final long serialVersionUID = 1L;
        final Status status; Stopped(Status status,String message) { super(message,null,false,false); this.status=status; }
    }
    private final class Run {
        final long began; final Input input; final Cancellation cancellation; int expanded;
        Run(long began,Input input,Cancellation cancellation) { this.began=began;this.input=input;this.cancellation=cancellation; }
        long elapsed() { return Math.max(0,nanoTime.getAsLong()-began); }
        int pulses;
        void pulse() { if ((++pulses&15)==0) poll(); }
        void poll() {
            if(cancellation.cancelled() || Thread.currentThread().isInterrupted()) throw new Stopped(Status.CANCELLED,"Cancelled before validated publication");
            if(elapsed()>=input.budget().timeoutNanos()) throw new Stopped(Status.TIMEOUT,"Monotonic search/validation budget exhausted");
        }
        Output fail(Status status,String detail) { return new Output(status,List.of(),elapsed(),expanded,detail); }
    }
}
