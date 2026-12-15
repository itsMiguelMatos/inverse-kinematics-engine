package io.miguelmatos.ik;
import java.util.*;
/** Position-only single-chain FABRIK, no joint angle constraints. */
public final class Fabrik {
 public enum Status{CONVERGED,OUTSIDE_REACH,INSIDE_REACH_HOLE,ITERATION_LIMIT}
 public record Result(List<Vec3> joints,Status status,int iterations,double targetError,double maxLengthError){public Result{joints=List.copyOf(joints);}}
 private static Vec3 direction(Vec3 delta,Vec3 fallback){return delta.norm()>1e-14?delta.unit():fallback.unit();}
 public static Result solve(List<Vec3> initial,Vec3 target,double tolerance,int limit){
  var seed=List.copyOf(initial);Objects.requireNonNull(target);if(seed.size()<2||seed.size()>4096||!Double.isFinite(tolerance)||tolerance<=0||limit<1||limit>100000)throw new IllegalArgumentException("Invalid solver parameters");
  int n=seed.size();Vec3[] p=seed.toArray(Vec3[]::new);double[] length=new double[n-1];Vec3[] original=new Vec3[n-1];double total=0,longest=0;int largest=0;
  for(int i=0;i<n-1;i++){Vec3 d=p[i+1].sub(p[i]);length[i]=d.norm();if(length[i]<1e-10||!Double.isFinite(length[i]))throw new IllegalArgumentException("Invalid segment length");original[i]=d.unit();total+=length[i];if(length[i]>longest){longest=length[i];largest=i;}}
  if(!Double.isFinite(total))throw new IllegalArgumentException("Chain length overflow");Vec3 root=p[0];double distance=target.sub(root).norm();double inner=Math.max(0,longest-(total-longest));Vec3 axis=direction(target.sub(root),original[0]);
  if(distance>total||distance<inner){boolean outside=distance>total;for(int i=0;i<n-1;i++)p[i+1]=p[i].add(axis.mul(length[i]*(outside||i==largest?1:-1)));return result(p,length,target,outside?Status.OUTSIDE_REACH:Status.INSIDE_REACH_HOLE,0);}
  if(p[n-1].sub(target).norm()<=tolerance)return result(p,length,target,Status.CONVERGED,0);
  // A perfectly straight seed and collinear target can stall. Bend the interior seed only.
  boolean collinear=true;for(int i=1;i<n;i++)if(p[i].sub(root).cross(axis).norm()>1e-10*total){collinear=false;break;}
  if(collinear&&n>2){Vec3 helper=Math.abs(axis.x())<.8?new Vec3(1,0,0):new Vec3(0,1,0);Vec3 perpendicular=axis.cross(helper).unit();for(int i=1;i<n-1;i++)p[i]=p[i].add(perpendicular.mul(.05*total*Math.sin(Math.PI*i/(n-1))));}
  for(int step=1;step<=limit;step++){
   p[n-1]=target;for(int i=n-2;i>=0;i--)p[i]=p[i+1].add(direction(p[i].sub(p[i+1]),original[i].mul(-1)).mul(length[i]));
   p[0]=root;for(int i=0;i<n-1;i++)p[i+1]=p[i].add(direction(p[i+1].sub(p[i]),original[i]).mul(length[i]));
   if(p[n-1].sub(target).norm()<=tolerance)return result(p,length,target,Status.CONVERGED,step);
  }return result(p,length,target,Status.ITERATION_LIMIT,limit);
 }
 private static Result result(Vec3[] p,double[] len,Vec3 target,Status status,int steps){double error=0;for(int i=0;i<len.length;i++)error=Math.max(error,Math.abs(p[i+1].sub(p[i]).norm()-len[i]));return new Result(Arrays.asList(p),status,steps,p[p.length-1].sub(target).norm(),error);}
}
