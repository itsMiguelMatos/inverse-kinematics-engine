# Inverse Kinematics Engine

**Moving the end of a chain while keeping its segments the same length**

Consider a character with a shoulder, elbow, wrist and a short tool at the end of its arm. A user moves the tool to a new location. Moving every joint independently would stretch the arm; solving rotations manually requires knowing how the joints affect one another. The question addressed here is smaller: find joint positions for a single rooted chain, with fixed segment lengths and a requested end position in 3D.

The library uses Forward And Backward Reaching Inverse Kinematics (FABRIK), following the position-based approach described by Aristidou and Lasenby in 2011. It returns a pose, a status and residuals, rather than silently treating every target as reachable.

![Orthographic projections of the returned pose](docs/pose.svg)

The initial chain has lengths 2, 1.5 and 1. The target is (2.2, 1.5, 0.8). The two projections are made from the positions returned by the Java program; see [pose.csv](docs/pose.csv) and [solver-output.txt](docs/solver-output.txt). They are not an artist's representation of an arm.

## Run the solver

```sh
java -jar dist/app.jar examples/arm.csv 2.2 1.5 0.8
```

The CSV is one x,y,z position per line. The first joint is the root. No angles, rotations or skeleton files are required. Java 17 or newer is sufficient; rebuild with `build.bat` or `sh build.sh`.

```text
status       CONVERGED
iterations   5
end error    1.20905150178e-10
length error 2.22044604925e-16
```

These two errors are not interchangeable. The end error measures how far the final joint is from the target. The length error is the largest absolute difference between an original segment length and its reconstructed length. A pose can preserve every length and still fail to reach the target.

## Why two passes are needed

Given two points P and Q and a required length L, the point on the line from P towards Q at that length is:

```text
newQ = P + L * (Q - P) / |Q - P|
```

This operation is used repeatedly in `Fabrik.solve()`. In the forward reaching pass, the final joint is temporarily placed at the target. Each preceding joint is moved onto the sphere centered at its successor, with radius equal to the corresponding segment length. The root may move during this pass. The backward reaching pass restores the original root and reconstructs every following joint using the same lengths. Repeating these passes reduces the endpoint residual in many cases.

```text
Forward reaching:   root <- elbow <- wrist <- target
Backward reaching:  fixed root -> elbow -> wrist -> end
```

There is no explicit angle calculation in this implementation. If two joints coincide during a pass, a fallback direction derived from the original segment avoids division by zero. A perfectly straight seed with a collinear internal target may otherwise stall in a symmetric configuration. The implementation introduces a small deterministic transverse bend in the interior seed when that case is detected. This is a practical initialization choice, not a joint constraint or an anatomical rule.

## Some targets cannot be reached

The reachability of an unrestricted chain depends on its segment lengths. The maximum distance from the root is their sum. If a single segment is longer than all the others combined, a central region is also unreachable.

```text
outer radius = sum(L_i)
inner radius = max(0, 2 * max(L_i) - outer radius)
```

For a chain with lengths 5 and 1, the target distance must be between 4 and 6. A target one unit from the root is impossible, even though it is closer than the maximum reach. The inner radius follows from the reverse triangle inequality. The implementation explicitly handles both cases by aligning the segments along the target direction. Outside the outer radius all segments point outwards. Inside the hole the longest points outwards and the other segments point inwards.

For the example chain of length 4.5, a request at (8, 0, 0) produces `OUTSIDE_REACH` with residual 3.5, without iterations. The closest possible end is at (4.5, 0, 0). An iteration limit for a geometrically reachable target is instead reported as `ITERATION_LIMIT`; no promise of convergence is made.

## Use inside a geometry pipeline

```java
import io.miguelmatos.ik.*;
import java.util.List;

var chain = List.of(new Vec3(0, 0, 0), new Vec3(2, 0, 0),
                    new Vec3(3.5, 0, 0), new Vec3(4.5, 0, 0));
var pose = Fabrik.solve(chain, new Vec3(2.2, 1.5, 0.8), 1e-8, 1000);
if (pose.status() == Fabrik.Status.CONVERGED) {
    // Apply the returned positions to the host application's skeleton.
    System.out.println(pose.joints());
}
```

A rigging application could use these positions to derive bone transforms and update its skinning matrices. Neither of those operations is performed here. The algorithm has no preference for an elbow pole, twist orientation, joint angular limits or collision avoidance. A returned pose can bend the wrong way for a human limb. Those constraints belong to a more complete rigging solver and are not simulated by the demo.

Maven coordinates: `io.miguelmatos:inverse-kinematics-engine:1.0.0`. The JAR can also be added directly to the classpath. No external runtime dependencies.

## Local observations

For 100 seeded targets within a cube centered on the root, the example chain converged in all 100 cases at tolerance 1e-8 and an iteration cap of 1,000. The largest measured segment length error was 4.44089209850e-16. This is a sample of one chain, not a global convergence theorem. Separate checks exercised the outer reach, the inner hole and a collinear initial pose. The CLI allows other targets to be tried without rebuilding.

Each iteration performs two linear passes over the chain, giving O(n) work per iteration and O(n) storage. The input is bounded to 4,096 joints and 100,000 iterations. The solver rejects nearly zero input segments (length below 1e-10) and uses an absolute distance tolerance, so units matter. Rescale unusually small or large models before use.

`Fabrik.java` owns the algorithm and result status, `Vec3.java` provides vector operations, and `Main.java` converts CSV and command-line input into a library call.

Reference: Andreas Aristidou and Joan Lasenby, [FABRIK: A fast, iterative solver for the inverse kinematics problem](https://doi.org/10.1016/j.gmod.2011.05.003), *Graphical Models* 73(5), 243–260, 2011.

Compiled with JDK 21 targeting Java 17. Native Windows execution and Maven compilation were not checked.
