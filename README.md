# VABimAI Geometry

[![Geometry checks](https://github.com/ALEX2823612312/vabimai-geometry/actions/workflows/checks.yml/badge.svg)](https://github.com/ALEX2823612312/vabimai-geometry/actions/workflows/checks.yml)

Compute the volume left after a cut in a rectangular member, including inclined members. This C# extraction from VABimAI runs on the .NET 8 SDK without Autodesk Revit or additional packages. The source contains the convex clipping kernel, planar mesh checks and the subset of framing geometry needed to create oriented boxes.

## Try a cut

```sh
dotnet run --project tests -c Release
```

A 1,000 × 100 × 100 mm beam intersects a cutter along the last 50 mm. The [example](tests/Program.cs) subtracts the cutter, sums the remaining pieces and checks that 500,000 mm³ was removed. Then it runs 1,000 axis-aligned cases, 500 inclined cuts and 200 short-edge cases. The inclined cases test volume conservation and mesh topology. They are internal consistency checks.

## Use the library

Reference [VABimAI.Geometry.csproj](src/VABimAI.Geometry.csproj) and import `VABimAI.AI`. For two valid cells, use `stock.Minus(cutter)` to return the remaining convex pieces. Sum the volume of those pieces before subtracting from the original volume. Keep all coordinates in millimetres. Each box requires a centre, three orthonormal axes and three positive half-lengths.

Only use convex cells with consistently wound planar faces and finite coordinates. The clipping routine uses floating point with a 0.000001 mm distance tolerance. This is a geometric test. It does not assess structural adequacy or whether a joint is intentional.

## Проверка на русском

Выполните команду выше. Пример проверяет вырез длиной 50 мм на конце балки сечением 100 × 100 мм. Ожидаемый объём выреза равен 500 000 мм³. В [примере со шкафом](https://github.com/ALEX2823612312/va3dcad-furniture/tree/main/tests/integration) этот же алгоритм отделяет касание деталей от пересечения.

[Report an issue](https://github.com/ALEX2823612312/vabimai-geometry/issues/new) with a small synthetic example, units and expected volume. Do not upload client models. This module is licensed under [GNU GPL version 3 or later](LICENSE). The VABimAI add-in is outside the scope of this distribution.
