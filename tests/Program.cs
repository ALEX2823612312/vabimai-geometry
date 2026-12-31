using VABimAI.AI;
static FramingCheck.Box Box(double x,double y,double z,double w,double d,double h)=>new(){C=new(x+w/2,y+d/2,z+h/2),A=new[]{new FramingCheck.V(1,0,0),new(0,1,0),new(0,0,1)},E=new[]{w/2,d/2,h/2}};
var stock = ConvexCell.Box(Box(0,0,0,1000,100,100));
var cutter = ConvexCell.Box(Box(950,0,0,100,100,100));
var removed = stock.Volume - stock.Minus(cutter).Sum(part => part.Volume);
if (Math.Abs(removed - 500000) > 1e-5) throw new Exception("End cut volume mismatch");
Console.WriteLine($"End cut removed {removed:F0} mm³");
var random=new Random(329);
for(var i=0;i<1000;i++)
{
    var x=random.NextDouble()*1800-400;var y=random.NextDouble()*1800-400;var z=random.NextDouble()*1800-400;
    var a=ConvexCell.Box(Box(0,0,0,1000,1000,1000));var b=ConvexCell.Box(Box(x,y,z,600,800,500));
    double O(double start,double size)=>Math.Max(0,Math.Min(1000,start+size)-Math.Max(0,start));
    var expected=1e9-O(x,600)*O(y,800)*O(z,500);var pieces=a.Minus(b).ToList();
    if(Math.Abs(pieces.Sum(p=>p.Volume)-expected)>Math.Max(.001,expected*1e-9))throw new Exception("Volume mismatch "+i);
    if(pieces.Any(p=>p.Minus(b).Sum(q=>q.Volume)<p.Volume-.001))throw new Exception("Intersection remained "+i);
    foreach(var piece in pieces)
    {
        var triangles=new List<PlanarBody.T>();
        foreach(var face in piece.Faces)
        {
            var n=(face[1]-face[0]).Cross(face[2]-face[0]).N;
            if(!PlanarBody.TriangulatePolygon(face.Select(p=>new PlanarBody.V(p.X,p.Y,p.Z)),new(n.X,n.Y,n.Z),out var ts))throw new Exception("Face invalid "+i);
            triangles.AddRange(ts);
        }
        var body=new PlanarBody(triangles);if(!body.Valid)throw new Exception("Cell not manifold "+i+": "+body.InvalidReason);
    }
}
Console.WriteLine("PASS 1000 convex difference volume and separation controls");
for(var i=0;i<500;i++)
{
    var angle=random.NextDouble()*Math.PI*2;
    var a=ConvexCell.Box(FramingCheck.BoxOf(new(){P0=new(1000,2000,3000),P1=new(1000+Math.Cos(angle)*7000,2000+Math.Sin(angle)*7000,5000),W=50,H=250,Justify="top"}));
    var b=ConvexCell.Box(FramingCheck.BoxOf(new(){P0=new(-1000,4000,3500),P1=new(9000,1000,5500),W=150,H=300,Justify="top"}));
    var pieces=a.Minus(b).ToList();var inside=a;
    foreach(var face in b.Faces){var n=(face[1]-face[0]).Cross(face[2]-face[0]).N;if(inside!=null)inside=inside.Clip(n,n.Dot(face[0]));}
    if(Math.Abs(pieces.Sum(p=>p.Volume)+(inside?.Volume??0)-a.Volume)>a.Volume*1e-8)throw new Exception("Inclined partition volume mismatch "+i);
    foreach(var piece in pieces)
    {
        var triangles=new List<PlanarBody.T>();
        foreach(var face in piece.Faces)
        {
            var n=(face[1]-face[0]).Cross(face[2]-face[0]).N;
            if(!PlanarBody.TriangulatePolygon(face.Select(p=>new PlanarBody.V(p.X,p.Y,p.Z)),new(n.X,n.Y,n.Z),out var ts))throw new Exception("Inclined face invalid "+i);
            triangles.AddRange(ts);
        }
        var body=new PlanarBody(triangles);if(!body.Valid)throw new Exception("Inclined cell not manifold "+i+": "+body.InvalidReason);
    }
}
Console.WriteLine("PASS 500 inclined convex difference volume and manifold controls");
for(var i=0;i<200;i++)
{
    var original=ConvexCell.Box(Box(0,0,0,1000,500,250));
    var tiny=.01+random.NextDouble()*.5;
    var cell=original.Clip(new FramingCheck.V(-1,-1,-1).N,-tiny/Math.Sqrt(3));
    var result=cell.RegularizeShortEdges(.8);
    if(result==null||result.Volume>cell.Volume+1e-5)throw new Exception("Regularization expanded or destroyed stock");
    foreach(var face in cell.Faces)
    {
        var n=(face[1]-face[0]).Cross(face[2]-face[0]).N;var d=n.Dot(face[0]);
        if(result.Vertices.Any(p=>n.Dot(p)>d+1e-5))throw new Exception("Regularization vertex outside original solid");
    }
    if(result.Faces.SelectMany(f=>f.Select((p,k)=>(p-f[(k+1)%f.Count]).Len)).Any(l=>l<.8-1e-6))throw new Exception("Short edge remained");
}
Console.WriteLine("PASS 200 short-edge regularization controls: contained in original solid, no expansion, no short edges");
