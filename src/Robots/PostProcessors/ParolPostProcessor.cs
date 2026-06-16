using static System.Math;

namespace Robots;

// Minimal PAROL6 postprocessor: emits the arm's native RBTscript so Create Program
// works and produces readable output. Joint values are degrees in the real PAROL6
// convention (command == commander joint angle, identity conversion). The primary
// Tier-2 control path is joint-angle export to PAROL6-python-API; this is the
// native-program (Option A) fallback.
class ParolPostProcessor : IPostProcessor
{
    public List<List<List<string>>> GetCode(RobotSystem system, Program program)
    {
        PostProcessorUtil.RejectMultiFile(program, "PAROL6");

        var code = new List<string> { "Begin()" };

        foreach (var systemTarget in program.Targets)
        {
            var target = systemTarget.ProgramTargets[0].Target;

            if (target is JointTarget joint)
            {
                var j = joint.Joints;
                code.Add($"MoveJoint({Deg(j[0])},{Deg(j[1])},{Deg(j[2])},{Deg(j[3])},{Deg(j[4])},{Deg(j[5])},t=2)");
            }
            else if (target is CartesianTarget cartesian)
            {
                var n = system.PlaneToNumbers(cartesian.Plane);
                code.Add($"MovePose({string.Join(",", n.Select(x => x.ToString("0.###")))},t=2)");
            }
        }

        code.Add("End()");
        return [[code]];

        static string Deg(double radian) => (radian * 180.0 / PI).ToString("0.###");
    }
}
