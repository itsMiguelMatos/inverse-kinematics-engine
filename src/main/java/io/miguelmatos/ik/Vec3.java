package io.miguelmatos.ik;
public record Vec3(double x, double y, double z) {
    public Vec3 { if (!Double.isFinite(x)||!Double.isFinite(y)||!Double.isFinite(z)) throw new IllegalArgumentException("Non-finite vector"); }
    public Vec3 add(Vec3 v){return new Vec3(x+v.x,y+v.y,z+v.z);}
    public Vec3 sub(Vec3 v){return new Vec3(x-v.x,y-v.y,z-v.z);}
    public Vec3 mul(double s){return new Vec3(x*s,y*s,z*s);}
    public double dot(Vec3 v){return x*v.x+y*v.y+z*v.z;}
    public Vec3 cross(Vec3 v){return new Vec3(y*v.z-z*v.y,z*v.x-x*v.z,x*v.y-y*v.x);}
    public double norm(){return Math.hypot(Math.hypot(x,y),z);}
    public Vec3 unit(){double n=norm();if(n==0)throw new IllegalArgumentException("Zero direction");return new Vec3(x/n,y/n,z/n);}
    public double axis(int i){return switch(i){case 0->x;case 1->y;case 2->z;default->throw new IllegalArgumentException("axis");};}
}
