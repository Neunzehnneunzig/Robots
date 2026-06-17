using Rhino.Geometry;

namespace Robots;

public class SystemParol : CobotSystem
{
    internal SystemParol(SystemAttributes attributes, RobotParol robot)
        : base(attributes, robot)
    { }

    public override Manufacturers Manufacturer => Manufacturers.Parol;
    protected override IPostProcessor GetDefaultPostprocessor() => new ParolPostProcessor();

    // Pose representation for emitted code (ZYZ Euler degrees), matching PAROL6 MovePose.
    public override double[] PlaneToNumbers(Plane plane) => GeometryUtil.PlaneToEulerZYZDegrees(plane);
    public override Plane NumbersToPlane(double[] numbers) => GeometryUtil.EulerZYZDegreesToPlane(numbers);

    internal override void SaveCode(IProgram program, string folder)
    {
        if (program.Code is null)
            throw new InvalidOperationException("Program code was not generated.");

        _ = Directory.CreateDirectory(folder);
        string filePath = Path.Combine(folder, $"{program.Name}.py");
        var code = program.Code[0][0];
        File.WriteAllText(filePath, string.Join("\n", code));
    }
}
