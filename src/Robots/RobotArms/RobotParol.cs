using static System.Math;
using Rhino.Geometry;
using static Robots.Util;

namespace Robots;

public class RobotParol : RobotArm
{
    internal RobotParol(string model, double payload, Plane basePlane, Mesh baseMesh, Joint[] joints)
        : base(model, Manufacturers.Parol, payload, basePlane, baseMesh, joints) { }

    // PAROL6 is a 6-DOF spherical-wrist arm; the general-purpose numerical solver
    // with standard DH plugs in directly (validated vs the PAROL6 URDF to 0.0011 mm).
    private protected override MechanismKinematics CreateSolver() => new NumericalKinematics(this);

    // First-class: input joint values are the real PAROL6 joint angles -> identity conversion
    // (no per-joint sign/offset remap, unlike the brand masquerades).
    public override double DegreeToRadian(double degree, int i) => degree.ToRadians();
    public override double RadianToDegree(double radian, int i) => radian.ToDegrees();

    // Canonical PAROL6 standard DH (PAROL6_ROBOT.py: alpha = [-90,180,90,-90,90,180]).
    protected override double[] DefaultAlpha => [-HalfPI, PI, HalfPI, -HalfPI, HalfPI, PI];

    // Home/reference pose where the link meshes are authored = commander standby
    // [0,-90,180,0,0,180] deg (within the real joint limits, unlike the URDF zero pose).
    protected override double[] DefaultTheta => [0, -HalfPI, PI, 0, 0, PI];

    protected override int[] DefaultSign => [1, 1, 1, 1, 1, 1];
}
