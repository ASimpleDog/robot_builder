"""Runs inside Autodesk Fusion: builds a design from the part list that ``robot_bones.fusion.plan`` writes.

This file uses the standard library and Fusion's own ``adsk`` modules only, so Fusion can run it as it is.
``build(plan)`` makes, in the active design:

- one user parameter per spec parameter and motor dimension, and one angle parameter ``q_<joint>`` per joint;
- one stator and one rotor component per motor type, used once per joint, drawn from the motor's parameters, with the
  three key points (``mount``, ``out``, ``back``) as construction points and the two interfaces as joint origins;
- one component per link, with a joint origin for the motor that drives it and one for every motor it carries;
- per joint a rigid joint (stator on its link), a revolute joint (rotor in stator, angle ``q_<joint>``) and a
  second rigid joint (the driven link on the rotor's output face);
- one configuration row per pose or preset in the part list.

Lengths in the part list are millimetres, Fusion's API works in centimetres.
"""

import json
import math
import time

import adsk.core
import adsk.fusion

GROUP = "robot_bones"  # attribute group on everything this file creates
VI = adsk.core.ValueInput
P3 = adsk.core.Point3D
NEW_BODY = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
TOL_MM = 1e-3  # a new shape may miss the part list by this much before the build stops


class BuildError(RuntimeError):
    pass


def _is_zero(s):
    return s["expr"] in ("0 mm", "0")


def _vi(s):
    return VI.createByString(s["expr"] if isinstance(s, dict) else s)


def _framed(plan):
    """The parts of the part list that carry frames, as ``{key of the part: its frames}``."""
    out = {"link:" + link["name"]: link.get("frames", ()) for link in plan["links"]}
    out.update({"accessory:" + a["name"]: a.get("frames", ()) for a in plan.get("accessories", ())})
    return out


class Builder:
    def __init__(self, plan, design=None, log=print):
        self.plan = plan
        self.app = adsk.core.Application.get()
        self.design = design or adsk.fusion.Design.cast(self.app.activeProduct)
        if self.design is None:
            raise BuildError("open a Fusion design first")
        if self.design.designType != adsk.fusion.DesignTypes.ParametricDesignType:
            raise BuildError("the design must capture its history (parametric), or parameters cannot drive it")
        self.root = self.design.rootComponent
        self.log = log
        self._planes = {}
        self._points = {}
        self._appearances = {}
        self._flip = {}  # per origin plane: -1 if a positive offset runs against the axis
        self.links = {link["name"]: link for link in plan["links"]}

    # -- lookups, so a build can go on where an earlier call stopped --------------------------------------------
    def component(self, name):
        for i in range(self.design.allComponents.count):
            c = self.design.allComponents.item(i)
            if c.name == name:
                return c
        return None

    def occurrence(self, key):
        """The part with this key, if an earlier call finished it. One that was left half made is removed."""
        for i in range(self.root.occurrences.count):
            o = self.root.occurrences.item(i)
            a = o.attributes.itemByName(GROUP, "part")
            if a is not None and a.value == key:
                if o.attributes.itemByName(GROUP, "done") is not None:
                    return o
                o.deleteMe()
                return None
        return None

    def _new_occurrence(self, comp_name, key):
        comp = self.component(comp_name)
        identity = adsk.core.Matrix3D.create()
        if comp is None:
            occ = self.root.occurrences.addNewComponent(identity)
            occ.component.name = comp_name
            fresh = True
        else:
            occ = self.root.occurrences.addExistingComponent(comp, identity)
            fresh = False
        occ.attributes.add(GROUP, "part", key)
        return occ, fresh

    # -- parameters ---------------------------------------------------------------------------------------------
    def parameters(self):
        ups = self.design.userParameters
        rows = [(p["name"], p["expr"], p["unit"], p.get("comment", "")) for p in self.plan["params"]]
        rows += [
            (a["name"], "{} deg".format(repr(float(a["value"]))), "deg", "joint angle") for a in self.plan["angles"]
        ]
        made = 0
        for name, expr, unit, comment in rows:
            p = ups.itemByName(name)
            if p is None:
                ups.add(name, VI.createByString(expr), unit, comment)
                made += 1
            elif p.expression != expr:
                p.expression = expr
        self.log(f"parameters: {len(rows)} ({made} new)")

    # -- construction geometry ----------------------------------------------------------------------------------
    def _plane(self, comp, axis, s):
        """The plane ``axis = s`` of a component: an origin plane, or one offset from it by the expression."""
        base = (comp.yZConstructionPlane, comp.xZConstructionPlane, comp.xYConstructionPlane)[axis]
        if _is_zero(s):
            return base
        key = (comp.name, axis, s["expr"])
        if key in self._planes:
            return self._planes[key]
        sign = self._flip.get(axis, 1)
        inp = comp.constructionPlanes.createInput()
        inp.setByOffset(base, VI.createByString(s["expr"] if sign > 0 else "-({})".format(s["expr"])))
        pl = comp.constructionPlanes.add(inp)
        got = pl.geometry.origin.asArray()[axis] * 10.0
        if abs(got - s["value"]) > TOL_MM and abs(got + s["value"]) <= TOL_MM and axis not in self._flip:
            # this origin plane faces against its axis: offsets from it are written with a minus sign from now on
            self._flip[axis] = -1
            adsk.fusion.ConstructionPlaneOffsetDefinition.cast(pl.definition).offset.expression = "-({})".format(
                s["expr"]
            )
            got = pl.geometry.origin.asArray()[axis] * 10.0
        if abs(got - s["value"]) > TOL_MM:
            raise BuildError(
                "{}: plane {} = {} is at {:.4f} mm, expected {:.4f}".format(
                    comp.name, "xyz"[axis], s["expr"], got, s["value"]
                )
            )
        self._flip.setdefault(axis, 1)
        pl.isLightBulbOn = False
        pl.name = "{} = {}".format("xyz"[axis], s["expr"])
        self._planes[key] = pl
        return pl

    def _point(self, comp, vec, name=None):
        """A construction point at three expressions, as the meeting point of three planes."""
        if all(_is_zero(s) for s in vec) and name is None:
            return comp.originConstructionPoint
        key = (comp.name,) + tuple(s["expr"] for s in vec)
        if key in self._points and name is None:
            return self._points[key]
        inp = comp.constructionPoints.createInput()
        inp.setByThreePlanes(*(self._plane(comp, k, vec[k]) for k in range(3)))
        cp = comp.constructionPoints.add(inp)
        got = [c * 10.0 for c in cp.geometry.asArray()]
        if max(abs(g - s["value"]) for g, s in zip(got, vec, strict=False)) > TOL_MM:
            raise BuildError("{}: point {} is at {}".format(comp.name, [s["expr"] for s in vec], got))
        if name:
            cp.name = name
        else:
            cp.isLightBulbOn = False
        self._points.setdefault(key, cp)
        return cp

    def _origin(self, comp, name, frame=None, flip=False, turn=False):
        """A joint origin. ``frame`` gives its z and x axes in the component and its offsets along its own axes;
        without one it sits on the component's origin with the component's axes. ``flip`` and ``turn`` correct an
        origin that Fusion built facing the other way (see ``_framed_joint``)."""
        jo = comp.jointOrigins.itemByName(name)
        if jo is not None:
            return jo
        inp = comp.jointOrigins.createInput(adsk.fusion.JointGeometry.createByPoint(comp.originConstructionPoint))
        if frame is not None:
            axes = (comp.xConstructionAxis, comp.yConstructionAxis, comp.zConstructionAxis)
            z, x = frame["z"], frame["x"]
            kz = max(range(3), key=lambda k: abs(z[k]))
            kx = max(range(3), key=lambda k: abs(x[k]))
            if abs(abs(z[kz]) - 1) < 1e-9 and abs(abs(x[kx]) - 1) < 1e-9:
                inp.zAxisEntity, inp.xAxisEntity = axes[kz], axes[kx]
                flip ^= z[kz] < 0  # flipping turns the origin half a turn about its x axis
                turn ^= x[kx] < 0
            else:
                # The two lines must be square to each other to the last digit. With the nine decimals of the part
                # list Fusion turns about a third of such origins half a turn about z.
                n = math.sqrt(sum(c * c for c in z))
                z = [c / n for c in z]
                d = sum(a * b for a, b in zip(x, z, strict=False))
                x = [a - d * b for a, b in zip(x, z, strict=False)]
                n = math.sqrt(sum(c * c for c in x))
                x = [c / n for c in x]
                inp.zAxisEntity, inp.xAxisEntity = self._direction(comp, z), self._direction(comp, x)
            inp.isFlipped = bool(flip)
            if turn:
                inp.angle = VI.createByString("180 deg")  # half a turn about its z axis
            off = frame["offset"]
            inp.offsetX, inp.offsetY, inp.offsetZ = _vi(off[0]), _vi(off[1]), _vi(off[2])
        jo = comp.jointOrigins.add(inp)
        jo.name = name
        return jo

    def _direction(self, comp, v):
        """A sketch line from the component's origin along ``v``, for a joint origin that is not along an axis."""
        sk = comp.sketches.itemByName("directions") or comp.sketches.add(comp.xYConstructionPlane)
        sk.name = "directions"
        sk.isLightBulbOn = False
        return sk.sketchCurves.sketchLines.addByTwoPoints(P3.create(0, 0, 0), P3.create(v[0], v[1], v[2]))

    # -- solids -------------------------------------------------------------------------------------------------
    @staticmethod
    def _extent(s):
        """The lowest and highest corner (mm, in its component) a solid of the part list should have; a rod only
        gives the middle of its box."""
        k = s["kind"]
        if k == "cyl":
            r, z0, z1 = s["r"]["value"], s["z0"]["value"], s["z1"]["value"]
            return (-r, -r, min(z0, z1)), (r, r, max(z0, z1))
        if k == "ball":
            c, r = [v["value"] for v in s["center"]], s["r"]["value"]
            return [v - r for v in c], [v + r for v in c]
        if k == "box" and not s.get("R"):
            c, e = [v["value"] for v in s["center"]], [v["value"] for v in s["size"]]
            return [c[i] - e[i] / 2 for i in range(3)], [c[i] + e[i] / 2 for i in range(3)]
        if k == "rod":
            mid = [(u["value"] + v["value"]) / 2.0 for u, v in zip(s["p0"], s["p1"], strict=False)]
            return mid, mid
        return None

    def _verify(self, comp, s):
        want = self._extent(s)
        body = comp.bRepBodies.itemByName(s["name"])
        if body is not None and s["kind"] == "path":
            # a swept body: its volume is the section times the length of its centre line, and its centre of mass
            # lies in the middle of that line (a tight corner takes a little off both)
            props = body.physicalProperties
            volume, centre = math.pi * s["r"]["value"] ** 2 * s["length"], s["centre"]
            if s.get("round"):  # the ball about each end adds half a ball beyond it
                line = s["fit"] if s["shape"] == "arc" else s["points"]
                ends = [[v["value"] for v in q] for q in (line[0], line[-1])]
                balls = 4.0 / 3.0 * math.pi * s["r"]["value"] ** 3
                centre = [
                    (volume * c + balls * (a + b) / 2.0) / (volume + balls)
                    for c, a, b in zip(centre, *ends, strict=False)
                ]
                volume += balls
            got = [c * 10.0 for c in props.centerOfMass.asArray()]
            off = max(abs(g - w) for g, w in zip(got, centre, strict=False))
            if abs(props.volume * 1000.0 - volume) > 0.02 * volume or off > max(0.5, 0.005 * s["length"]):
                raise BuildError(
                    "{}/{}: the rod is {:.0f} mm3 around {}, expected {:.0f} mm3 around {}".format(
                        comp.name,
                        s["name"],
                        props.volume * 1000.0,
                        [round(v, 2) for v in got],
                        volume,
                        [round(v, 2) for v in centre],
                    )
                )
            return
        if want is None or body is None:
            return
        bb = body.boundingBox
        lo, hi = [c * 10.0 for c in bb.minPoint.asArray()], [c * 10.0 for c in bb.maxPoint.asArray()]
        if s["kind"] == "rod":
            lo = hi = [(a + b) / 2.0 for a, b in zip(lo, hi, strict=False)]
        err = max(abs(g - w) for g, w in zip(list(lo) + list(hi), list(want[0]) + list(want[1]), strict=False))
        if err > TOL_MM:
            raise BuildError(
                "{}/{} is off by {:.4f} mm: it spans {} to {}, expected {} to {}".format(
                    comp.name,
                    s["name"],
                    err,
                    [round(v, 3) for v in lo],
                    [round(v, 3) for v in hi],
                    [round(v, 3) for v in want[0]],
                    [round(v, 3) for v in want[1]],
                )
            )
        if s["kind"] == "rod" and s.get("round"):
            r = s["r"]["value"]
            length = math.dist([v["value"] for v in s["p0"]], [v["value"] for v in s["p1"]])
            volume = math.pi * r * r * length + 4.0 / 3.0 * math.pi * r**3
            if abs(body.volume * 1000.0 - volume) > 1e-4 * volume:
                raise BuildError(
                    "{}/{}: the rod with round ends is {:.1f} mm3, expected {:.1f} mm3".format(
                        comp.name, s["name"], body.volume * 1000.0, volume
                    )
                )

    def verify(self):
        """Every solid of every component against the part list, after the joints have moved the parts."""
        n = 0
        for alias, m in self.plan["motors"].items():
            for part in ("stator", "rotor"):
                comp = self.component(f"{alias}_{part}")
                for s in m[part] if comp is not None else ():
                    self._verify(comp, s)
                    n += 1
        for part in self.plan["links"] + self.plan.get("accessories", []):
            comp = self.component(part["name"])
            for s in part["solids"] if comp is not None else ():
                self._verify(comp, s)
                n += 1
        self.log(f"solids: {n} match the part list")

    def _check(self, comp, body, lo, hi, what):
        bb = body.boundingBox
        got = [c * 10.0 for c in bb.minPoint.asArray()] + [c * 10.0 for c in bb.maxPoint.asArray()]
        want = list(lo) + list(hi)
        err = max(abs(g - w) for g, w in zip(got, want, strict=False))
        if err > TOL_MM:
            raise BuildError(f"{comp.name}/{body.name}: the {what} spans {[round(g, 4) for g in got]}, expected {want}")

    def _finish(self, body, s):
        body.name = s["name"]
        a = s.get("rgba")
        if a:
            ap = self._appearance(a)
            if ap is not None:
                body.appearance = ap
            if a[3] < 0.999:
                body.opacity = max(0.15, float(a[3]))
        return body

    def _appearance(self, rgba):
        key = tuple(int(round(c * 255)) for c in rgba[:3])
        if key in self._appearances:
            return self._appearances[key]
        name = "robot_bones {:02x}{:02x}{:02x}".format(*key)
        ap = self.design.appearances.itemByName(name)
        if ap is None:
            base = self._base_appearance()
            if base is not None:
                ap = self.design.appearances.addByCopy(base, name)
                prop = adsk.core.ColorProperty.cast(ap.appearanceProperties.itemById("opaque_albedo"))
                if prop is None:
                    for i in range(ap.appearanceProperties.count):
                        prop = adsk.core.ColorProperty.cast(ap.appearanceProperties.item(i))
                        if prop is not None:
                            break
                if prop is not None:
                    prop.value = adsk.core.Color.create(key[0], key[1], key[2], 255)
        self._appearances[key] = ap
        return ap

    def _base_appearance(self):
        if "base" not in self._appearances:
            found = None
            libs = self.app.materialLibraries
            for i in range(libs.count):
                lib = libs.item(i)
                for j in range(min(lib.appearances.count, 400)):
                    ap = lib.appearances.item(j)
                    if ap.id == "Prism-256" or ap.appearanceProperties.itemById("opaque_albedo") is not None:
                        found = ap
                        break
                if found is not None:
                    break
            self._appearances["base"] = found
        return self._appearances["base"]

    def _move(self, comp, body, vec):
        if all(_is_zero(s) for s in vec):
            return
        objs = adsk.core.ObjectCollection.create()
        objs.add(body)
        inp = comp.features.moveFeatures.createInput2(objs)
        inp.defineAsTranslateXYZ(_vi(vec[0]), _vi(vec[1]), _vi(vec[2]), False)  # in the component's own frame
        comp.features.moveFeatures.add(inp)

    def cylinder(self, comp, s):
        """A cylinder on the component's z axis from z0 to z1."""
        sk = comp.sketches.add(self._plane(comp, 2, s["z0"]))
        sk.name = s["name"]
        circle = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, s["r"]["value"] / 10.0)
        dim = sk.sketchDimensions.addDiameterDimension(
            circle, P3.create(s["r"]["value"] / 10.0, s["r"]["value"] / 10.0, 0)
        )
        dim.parameter.expression = s["d"]["expr"]
        ext = comp.features.extrudeFeatures.addSimple(sk.profiles.item(0), _vi(s["h"]), NEW_BODY)
        ext.name = s["name"]
        self._finish(ext.bodies.item(0), s)
        self._verify(comp, s)

    def box(self, comp, s):
        """A box: a rectangle with one corner on the origin, extruded, then moved to its place."""
        w, d, h = (c["value"] for c in s["size"])
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.name = s["name"]
        lines = sk.sketchCurves.sketchLines.addTwoPointRectangle(P3.create(0, 0, 0), P3.create(w / 10.0, d / 10.0, 0))
        gc = sk.geometricConstraints
        horizontal, vertical = [], []
        for i in range(4):
            ln = lines.item(i)
            a, b = ln.startSketchPoint.geometry, ln.endSketchPoint.geometry
            (horizontal if abs(a.y - b.y) < abs(a.x - b.x) else vertical).append(ln)
        for ln in horizontal:
            gc.addHorizontal(ln)
        for ln in vertical:
            gc.addVertical(ln)
        corner = min(
            (lines.item(i).startSketchPoint for i in range(4)), key=lambda p: abs(p.geometry.x) + abs(p.geometry.y)
        )
        gc.addCoincident(corner, sk.originPoint)
        dims = sk.sketchDimensions
        H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
        V = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
        a = horizontal[0]
        dims.addDistanceDimension(
            a.startSketchPoint, a.endSketchPoint, H, P3.create(w / 20.0, -0.5, 0)
        ).parameter.expression = s["size"][0]["expr"]
        b = vertical[0]
        dims.addDistanceDimension(
            b.startSketchPoint, b.endSketchPoint, V, P3.create(-0.5, d / 20.0, 0)
        ).parameter.expression = s["size"][1]["expr"]
        ext = comp.features.extrudeFeatures.addSimple(sk.profiles.item(0), _vi(s["size"][2]), NEW_BODY)
        ext.name = s["name"]
        body = ext.bodies.item(0)
        self._check(comp, body, (0, 0, 0), (w, d, h), "box before it is moved")
        if s.get("R"):
            self._move(comp, body, s["half_back"])  # centre on the origin, turn, then carry to the centre
            m = adsk.core.Matrix3D.create()
            R = s["R"]
            m.setWithArray(
                [R[0][0], R[0][1], R[0][2], 0, R[1][0], R[1][1], R[1][2], 0, R[2][0], R[2][1], R[2][2], 0, 0, 0, 0, 1]
            )
            objs = adsk.core.ObjectCollection.create()
            objs.add(body)
            inp = comp.features.moveFeatures.createInput2(objs)
            inp.defineAsFreeMove(m)
            comp.features.moveFeatures.add(inp)
            self._move(comp, body, s["center"])
        else:
            self._move(comp, body, s["corner"])
        self._finish(body, s)
        self._verify(comp, s)

    def ball(self, comp, s):
        """A ball: half a circle about the origin, turned once around, then moved to its centre."""
        r = s["r"]["value"]
        sk = comp.sketches.add(comp.xZConstructionPlane)
        sk.name = s["name"]
        arc = sk.sketchCurves.sketchArcs.addByCenterStartSweep(sk.originPoint, P3.create(r / 10.0, 0, 0), math.pi)
        line = sk.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint)
        sk.geometricConstraints.addHorizontal(line)
        sk.geometricConstraints.addMidPoint(sk.originPoint, line)
        dim = sk.sketchDimensions.addRadialDimension(arc, P3.create(r / 14.0, r / 14.0, 0))
        dim.parameter.expression = s["r"]["expr"]
        inp = comp.features.revolveFeatures.createInput(sk.profiles.item(0), line, NEW_BODY)
        inp.setAngleExtent(False, VI.createByString("360 deg"))
        rev = comp.features.revolveFeatures.add(inp)
        rev.name = s["name"]
        body = rev.bodies.item(0)
        self._move(comp, body, s["center"])
        self._finish(body, s)
        self._verify(comp, s)

    def rod(self, comp, s):
        """A round rod between two points that each follow their own expressions. With ``round`` in the part list
        each end carries a ball of the rod's radius, like a MuJoCo capsule; without it the ends are flat.

        The centre line is drawn on a plane through both points and a third one beside the second, and tied to the
        projections of the two points with coincident constraints. A line drawn straight from one projected point to
        the other moves with them in the sketch, but the pipe along it stays where it was."""
        d = [abs(v["value"] - u["value"]) for u, v in zip(s["p0"], s["p1"], strict=False)]
        if max(d) < 0.01:
            self.log("{}/{}: both ends are the same point, no rod".format(comp.name, s["name"]))
            return
        p0, p1 = self._point(comp, s["p0"]), self._point(comp, s["p1"])
        k = d.index(min(d))  # step aside along the axis the rod leans on least
        aside = list(s["p1"])
        aside[k] = {
            "expr": "50 mm" if _is_zero(aside[k]) else "{} + 50 mm".format(aside[k]["expr"]),
            "value": aside[k]["value"] + 50.0,
        }
        inp = comp.constructionPlanes.createInput()
        inp.setByThreePoints(p0, p1, self._point(comp, aside))
        plane = comp.constructionPlanes.add(inp)
        plane.isLightBulbOn = False
        plane.name = "through " + s["name"]
        sk = comp.sketches.add(plane)
        sk.name = s["name"]
        a = adsk.fusion.SketchPoint.cast(sk.project(p0).item(0))
        b = adsk.fusion.SketchPoint.cast(sk.project(p1).item(0))
        ga, gb = a.geometry, b.geometry
        line = sk.sketchCurves.sketchLines.addByTwoPoints(
            P3.create(ga.x + 0.1 * (gb.x - ga.x), ga.y + 0.1 * (gb.y - ga.y), 0),
            P3.create(ga.x + 0.9 * (gb.x - ga.x), ga.y + 0.9 * (gb.y - ga.y), 0),
        )
        sk.geometricConstraints.addCoincident(line.startSketchPoint, a)
        sk.geometricConstraints.addCoincident(line.endSketchPoint, b)
        sk.isLightBulbOn = False
        path = comp.features.createPath(line, False)
        inp = comp.features.pipeFeatures.createInput(path, NEW_BODY)
        inp.sectionSize = _vi(s["d"])
        pipe = comp.features.pipeFeatures.add(inp)
        pipe.name = s["name"]
        body = pipe.bodies.item(0)
        if s.get("round"):
            body = self._round_ends(comp, body, s, s["p0"], s["p1"])
        self._finish(body, s)
        self._verify(comp, s)

    def _round_ends(self, comp, body, s, *ends):
        """A ball of the rod's radius about each end point, joined to the rod; returns the joined body.

        Each ball has its own sketch on the plane ``z = `` its point: half a circle about the point, turned once
        about its straight side. The sketch has no other shape in it and does not depend on where the rod points,
        so the ball stays a ball for every value of the parameters."""
        r = s["r"]["value"] / 10.0
        for tag, q in zip("ab", ends, strict=False):
            cp = self._point(comp, q)
            sk = comp.sketches.add(self._plane(comp, 2, q[2]))
            sk.name = "{} end {}".format(s["name"], tag)
            if cp == comp.originConstructionPoint:
                c = sk.originPoint
            else:
                c = adsk.fusion.SketchPoint.cast(sk.project(cp).item(0))
            g = c.geometry
            arc = sk.sketchCurves.sketchArcs.addByCenterStartSweep(c, P3.create(g.x + r, g.y, 0), math.pi)
            side = sk.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint)
            gc = sk.geometricConstraints
            if arc.centerSketchPoint != c:  # an arc drawn about a sketch point does not keep to that point
                gc.addCoincident(arc.centerSketchPoint, c)
            gc.addHorizontal(side)
            gc.addCoincident(c, side)
            dim = sk.sketchDimensions.addRadialDimension(arc, P3.create(g.x + r / 1.4, g.y + r / 1.4, 0))
            dim.parameter.expression = s["r"]["expr"]
            sk.isLightBulbOn = False
            inp = comp.features.revolveFeatures.createInput(sk.profiles.item(0), side, JOIN)
            inp.setAngleExtent(False, VI.createByString("360 deg"))
            inp.participantBodies = [body]
            rev = comp.features.revolveFeatures.add(inp)
            rev.name = sk.name
            body = rev.bodies.item(0)
        return body

    def path(self, comp, s):
        """A round rod along a line that bends: an arc (a link with a bulge) or straight legs with rounded corners
        (the ``bent`` style). It is one swept body, and it follows the parameters.

        The points of the line are construction points at their expressions. A 3D sketch takes a copy of each, and
        the curve is tied to the copies: a spline through the five points of an arc, or for the corners a guide line
        between each two neighbours, a leg on each guide and a fillet with its radius between each two legs."""
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.name = s["name"]
        gc = sk.geometricConstraints

        def copies(points):
            out = []
            for q in points:
                cp = self._point(comp, q)
                if cp == comp.originConstructionPoint:
                    out.append(sk.originPoint)
                else:
                    out.append(adsk.fusion.SketchPoint.cast(sk.include(cp).item(0)))
            return out

        def between(a, b, f):
            return P3.create(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f)

        if s["shape"] == "arc":
            pts = copies(s["fit"])
            through = adsk.core.ObjectCollection.create()
            for q in pts:
                through.add(q.geometry)
            spline = sk.sketchCurves.sketchFittedSplines.add(through)
            for k, q in enumerate(pts):
                gc.addCoincident(spline.fitPoints.item(k), q)
            path = comp.features.createPath(spline, False)
        else:
            pts = copies(s["points"])
            legs = []
            for a, b in zip(pts, pts[1:], strict=False):
                ga, gb = a.geometry, b.geometry
                guide = sk.sketchCurves.sketchLines.addByTwoPoints(between(ga, gb, 0.2), between(ga, gb, 0.8))
                guide.isConstruction = True
                gc.addCoincident(guide.startSketchPoint, a)
                gc.addCoincident(guide.endSketchPoint, b)
                leg = sk.sketchCurves.sketchLines.addByTwoPoints(between(ga, gb, 0.1), between(ga, gb, 0.9))
                gc.addCollinear(leg, guide)
                legs.append(leg)
            gc.addCoincident(legs[0].startSketchPoint, pts[0])
            gc.addCoincident(legs[-1].endSketchPoint, pts[-1])
            for k, r in enumerate(s["radii"]):
                one, two = legs[k], legs[k + 1]
                gc.addCoincident(one.endSketchPoint, pts[k + 1])
                gc.addCoincident(two.startSketchPoint, pts[k + 1])
                arc = sk.sketchCurves.sketchArcs.addFillet(
                    one,
                    between(one.startSketchPoint.geometry, one.endSketchPoint.geometry, 0.5),
                    two,
                    between(two.startSketchPoint.geometry, two.endSketchPoint.geometry, 0.5),
                    r["value"] / 10.0,
                )
                c = arc.centerSketchPoint.geometry
                dim = sk.sketchDimensions.addRadialDimension(arc, P3.create(c.x + 0.3, c.y + 0.2, c.z + 0.3))
                dim.parameter.expression = r["expr"]
            path = comp.features.createPath(legs[0], True)
        sk.isLightBulbOn = False
        inp = comp.features.pipeFeatures.createInput(path, NEW_BODY)
        inp.sectionSize = _vi(s["d"])
        pipe = comp.features.pipeFeatures.add(inp)
        pipe.name = s["name"]
        body = pipe.bodies.item(0)
        if s.get("round"):
            line = s["fit"] if s["shape"] == "arc" else s["points"]
            body = self._round_ends(comp, body, s, line[0], line[-1])
        self._finish(body, s)
        self._verify(comp, s)

    def solids(self, comp, items):
        make = {"cyl": self.cylinder, "box": self.box, "ball": self.ball, "rod": self.rod, "path": self.path}
        for s in items:
            make[s["kind"]](comp, s)

    # -- parts --------------------------------------------------------------------------------------------------
    def _motor_part(self, alias, part, key):
        """One more stator or rotor of a motor type; the first one is drawn, the rest reuse its component."""
        m = self.plan["motors"][alias]
        occ, fresh = self._new_occurrence(f"{alias}_{part}", key)
        comp = occ.component
        if fresh:
            self.solids(comp, m[part])
            self._origin(comp, "axis")
            if part == "stator":
                self._origin(comp, "mount")
                for name in ("mount", "out", "back"):
                    z = m["points"][name]
                    zero = {"expr": "0 mm", "value": 0.0}
                    self._point(comp, [zero, zero, z], name)
                try:
                    comp.description = m["label"]
                except RuntimeError:
                    pass  # Fusion refuses a description while it works offline; the build goes on without it
                for k, v in m["properties"].items():
                    comp.attributes.add(GROUP, k, repr(v))
            else:
                zero = {"expr": "0 mm", "value": 0.0}
                self._origin(comp, "output", {"z": [0, 0, 1], "x": [1, 0, 0], "offset": [zero, zero, m["face"]]})
        occ.attributes.add(GROUP, "done", "1")
        return occ

    def _link_part(self, name):
        link = self.links[name]
        occ, fresh = self._new_occurrence(name, "link:" + name)
        comp = occ.component
        if fresh:
            self.solids(comp, link["solids"])
            for pname, vec in link["points"].items():
                self._point(comp, vec, pname)
        occ.attributes.add(GROUP, "done", "1")
        return occ

    def _joint(self, name, one, two, angle=None, limits=None):
        """Bring joint origin ``one`` onto ``two``. With ``angle`` the first part turns about z by that expression."""
        j = self.root.joints.itemByName(name)
        if j is not None:
            return j
        inp = self.root.joints.createInput(one, two)
        if limits is None:
            inp.setAsRigidJointMotion()
        else:
            inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        if angle:
            inp.angle = VI.createByString(angle)
        j = self.root.joints.add(inp)
        j.name = name
        if limits is not None and limits != ():
            lim = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion).rotationLimits
            lim.isMinimumValueEnabled = lim.isMaximumValueEnabled = True
            lim.minimumValue, lim.maximumValue = math.radians(limits[0]), math.radians(limits[1])
        return j

    @staticmethod
    def _pose_matches(ref, occ, frame, origin):
        """Whether ``occ`` sits in ``ref`` with the frame's axes and its origin on ``origin`` (mm)."""
        m, inv = occ.transform2.copy(), ref.transform2.copy()
        inv.invert()
        m.transformBy(inv)
        o, x, _, z = m.getAsCoordinateSystem()
        if max(abs(a - b) for a, b in zip(x.asArray(), frame["x"], strict=False)) > 1e-6:
            return False
        if max(abs(a - b) for a, b in zip(z.asArray(), frame["z"], strict=False)) > 1e-6:
            return False
        return max(abs(a * 10.0 - b) for a, b in zip(o.asArray(), origin, strict=False)) < TOL_MM

    def _framed_joint(self, name, owner, origin_name, frame, other, other_origin, owner_moves, origin, angle=None):
        """A rigid joint between a joint origin that has a frame of its own (on ``owner``) and a plain one. With
        ``angle`` the other part is turned about the frame's z by that expression.

        Fusion decides which way a joint origin faces from the entities it is given. The result is measured, and
        if the parts sit the wrong way round the origin is made again flipped, turned, or both."""
        comp = owner.component
        existing = comp.jointOrigins.itemByName(origin_name)
        for flip, turn in ((False, False), (False, True), (True, False), (True, True)):
            jo = existing or self._origin(comp, origin_name, frame, flip, turn)
            a = jo.createForAssemblyContext(owner)
            b = other.component.jointOrigins.itemByName(other_origin).createForAssemblyContext(other)
            j = self._joint(name, a, b, angle) if owner_moves else self._joint(name, b, a, angle)
            want = frame
            if angle:  # the frame's x after the turn, by the angle the design has now
                t, (x, z) = j.angle.value, (frame["x"], frame["z"])
                side = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
                want = {"x": [math.cos(t) * u + math.sin(t) * v for u, v in zip(x, side, strict=False)], "z": z}
            if self._pose_matches(owner, other, want, origin):
                if flip or turn:
                    self.log(
                        "{}: joint origin made again{}{}".format(
                            name, " flipped" if flip else "", " turned" if turn else ""
                        )
                    )
                return j
            if existing is not None:
                break
            j.deleteMe()
            jo.deleteMe()
        raise BuildError(f"{name}: the parts do not meet the way the part list says")

    @staticmethod
    def _frame_matches(m, frame):
        """Whether the matrix ``m`` (in its component) is the frame of the part list: origin (mm), x and z axes."""
        o, x, _, z = m.getAsCoordinateSystem()
        if max(abs(a - b) for a, b in zip(x.asArray(), frame["x"], strict=False)) > 1e-6:
            return False
        if max(abs(a - b) for a, b in zip(z.asArray(), frame["z"], strict=False)) > 1e-6:
            return False
        return max(abs(a * 10.0 - p["value"]) for a, p in zip(o.asArray(), frame["pos"], strict=False)) < TOL_MM

    def _reference(self, comp, frame):
        """A joint origin that marks one frame of the part list in its link, under the frame's name. It carries no
        joint. Like the origins of the joints it is measured after it is made and made again if it faces another
        way. Only the frames the part list marks ``show`` have their light bulb on."""
        for flip, turn in ((False, False), (False, True), (True, False), (True, True)):
            jo = self._origin(comp, frame["name"], frame, flip, turn)
            if self._frame_matches(jo.transform, frame):
                jo.isLightBulbOn = bool(frame.get("show"))
                return jo
            jo.deleteMe()
        raise BuildError(
            "{}: the frame {} does not come out the way the part list says".format(comp.name, frame["name"])
        )

    def frames(self, deadline=None):
        """The frames of every link and accessory as joint origins, named as in the MJCF (see ``plan._frames``).
        Returns False if ``deadline`` (a time) passed before all of them were made; a later call makes the rest."""
        todo = _framed(self.plan)
        for key, frames in todo.items():
            comp = None
            for frame in frames:
                comp = comp or self.occurrence(key).component
                if comp.jointOrigins.itemByName(frame["name"]) is None:
                    self._reference(comp, frame)
            if deadline is not None and time.time() > deadline:
                return all(
                    self.occurrence(k).component.jointOrigins.itemByName(f["name"]) is not None
                    for k, fs in todo.items()
                    for f in fs
                )
        return True

    def base(self):
        key = "link:" + self.plan["base"]
        occ = self.occurrence(key)
        if occ is None:
            occ = self._link_part(self.plan["base"])
            occ.isGroundToParent = True
            self.log("link {}".format(self.plan["base"]))
        return occ

    def joint(self, j):
        """One joint: its stator on the parent link, its rotor in the stator, the driven link on the rotor."""
        name = j["name"]
        if self.root.joints.itemByName(name + "_out") is not None:
            return False
        t0 = time.time()
        parent = self.occurrence("link:" + j["parent"])
        mount = next(m for m in self.links[j["parent"]]["mounts"] if m["joint"] == name)
        stator = self.occurrence("stator:" + name) or self._motor_part(j["motor"], "stator", "stator:" + name)
        self._framed_joint(
            name + "_mount", parent, "mount_" + name, mount, stator, "mount", False, [v["value"] for v in mount["pos"]]
        )
        rotor = self.occurrence("rotor:" + name) or self._motor_part(j["motor"], "rotor", "rotor:" + name)
        angle = j["q"] if j["sign"] > 0 else "-{}".format(j["q"])
        limits = None
        if not j["locked"]:
            limits = ()
            if j["range"]:
                # Fusion counts a revolute joint's travel from the pose its angle parameter sets
                q0 = next(a["value"] for a in self.plan["angles"] if a["name"] == j["q"])
                lo, hi = j["range"][0] - q0, j["range"][1] - q0
                limits = (lo, hi) if j["sign"] > 0 else (-hi, -lo)
        self._joint(
            name,
            rotor.component.jointOrigins.itemByName("axis").createForAssemblyContext(rotor),
            stator.component.jointOrigins.itemByName("axis").createForAssemblyContext(stator),
            angle,
            limits,
        )
        child = self.occurrence("link:" + j["child"]) or self._link_part(j["child"])
        drive = self.links[j["child"]]["drive"]
        face = self.plan["motors"][j["motor"]]["face"]["value"]
        # seen from the driven link, the rotor's own origin lies the flange and adapter below the face it bolts to
        self._framed_joint(
            name + "_out",
            child,
            "drive",
            drive,
            rotor,
            "output",
            True,
            [p["value"] - z * face for p, z in zip(drive["pos"], drive["z"], strict=False)],
        )
        self.log("joint {}: {} -> {} ({:.1f} s)".format(name, j["parent"], j["child"], time.time() - t0))
        return True

    def accessory(self, a):
        """One accessory (a phone): a part of its own on its link. Its frame lies on the seat the part list gives in
        the link, turned about the seat's z by the part list's angle, an expression of the robot's parameters."""
        name = a["name"]
        if self.root.joints.itemByName(name + "_mount") is not None:
            return False
        t0 = time.time()
        key = "accessory:" + name
        occ = self.occurrence(key)
        if occ is None:
            occ, fresh = self._new_occurrence(name, key)
            if fresh:
                self.solids(occ.component, a["solids"])
                self._origin(occ.component, "seat")
                try:
                    occ.component.description = a["label"]
                except RuntimeError:
                    pass  # as for the motors: refused while Fusion works offline
            occ.attributes.add(GROUP, "done", "1")
        seat = a["seat"]
        self._framed_joint(
            name + "_mount",
            self.occurrence("link:" + a["link"]),
            "mount_" + name,
            seat,
            occ,
            "seat",
            False,
            [v["value"] for v in seat["pos"]],
            a["angle"]["expr"],
        )
        self.log("{} on {}, turned by {} ({:.1f} s)".format(name, a["link"], a["angle"]["expr"], time.time() - t0))
        return True

    # -- configurations -----------------------------------------------------------------------------------------
    def configurations(self):
        configs = self.plan["configurations"]
        d = self.design
        top = d.configurationTopTable if d.isConfiguredDesign else d.createConfiguredDesign()
        ups = d.userParameters
        units = {p["name"]: p["unit"] for p in self.plan["params"]}
        names = [a["name"] for a in self.plan["angles"]]
        for c in configs:
            names += [n for n in c["params"] if n not in names]
        columns = {}
        for i in range(top.columns.count):
            columns[top.columns.item(i).title] = top.columns.item(i)
        for n in names:
            if n not in columns:
                columns[n] = top.columns.addParameterColumn(ups.itemByName(n))
        rows = {top.rows.item(i).name: top.rows.item(i) for i in range(top.rows.count)}
        for k, c in enumerate(configs):
            row = rows.get(c["name"])
            if row is None:
                if k == 0:
                    row = top.rows.item(0)
                    row.name = c["name"]
                else:
                    row = top.rows.add(c["name"])
            for n in names:
                if n in c["q"]:
                    expr = "{} deg".format(repr(float(c["q"][n])))
                elif n in c["params"]:
                    expr = ("{} {}".format(repr(float(c["params"][n])), units.get(n, "mm"))).strip()
                else:
                    continue
                cell = adsk.fusion.ConfigurationParameterCell.cast(row.getCellByColumnId(columns[n].id))
                if cell.expression != expr:
                    cell.expression = expr
        top.rows.item(0).activate()
        self.log(f"configurations: {top.rows.count} rows, {top.columns.count} columns")

    def tidy(self):
        """Hide the joint glyphs and the joint origins that carry the joints: with one motor per joint they cover
        the model. Of the frames, the ones the part list marks ``show`` stay in view (the base and the feet). The
        rest stay in the browser, under Joint Origins of their link, where the eye of each brings it back."""
        self.root.isJointsFolderLightBulbOn = False
        for i in range(self.design.allComponents.count):
            self.design.allComponents.item(i).isJointOriginsFolderLightBulbOn = False
        for key, frames in _framed(self.plan).items():
            names = {f["name"] for f in frames}
            if not names:
                continue
            comp = self.occurrence(key).component
            for i in range(comp.jointOrigins.count):
                jo = comp.jointOrigins.item(i)
                if jo.name not in names:
                    jo.isLightBulbOn = False  # drive, mount_<joint>, seat: the origins the joints sit on
            comp.isJointOriginsFolderLightBulbOn = True

    # -- the whole build ----------------------------------------------------------------------------------------
    def run(self, budget_s=None, configurations=True, step=None):
        """Build what is still missing. With ``budget_s`` the call stops between joints once that many seconds have
        passed and returns False; call it again to go on. ``step(done, total, name)`` is called before every joint;
        if it returns False the build stops in the same way."""
        t0 = time.time()
        self.root.attributes.add(GROUP, "robot", self.plan["robot"])
        self.parameters()
        self.base()
        joints = self.plan["joints"]
        for n, j in enumerate(joints):
            if step is not None and step(n, len(joints), j["name"]) is False:
                self.log("stopped before joint {}".format(j["name"]))
                return False
            self.joint(j)
            if budget_s is not None and time.time() - t0 > budget_s:
                left = sum(1 for k in joints if self.root.joints.itemByName(k["name"] + "_out") is None)
                if left:
                    self.log(f"stopped after {time.time() - t0:.0f} s, {left} joints left")
                    return False
        for a in self.plan.get("accessories", ()):
            self.accessory(a)
        if not self.frames(None if budget_s is None else t0 + budget_s):
            self.log(f"stopped after {time.time() - t0:.0f} s, frames left")
            return False
        self.verify()
        self.tidy()
        if configurations and len(self.plan["configurations"]) > 1:
            self.configurations()
        self.log("done in %.0f s" % (time.time() - t0))
        return True


def build(plan, budget_s=None, configurations=True, log=print, step=None):
    return Builder(plan, log=log).run(budget_s, configurations, step)


def robot_name(design=None):
    """The robot the active design was built from, or None if this file did not build it."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    a = design.rootComponent.attributes.itemByName(GROUP, "robot") if design else None
    return a.value if a is not None else None


# -- reading a design back ---------------------------------------------------------------------------------------


def keypoints(design=None):
    """Where every key point of the active design is now (mm, in the root component): ``<joint>_mount``, ``_out``,
    ``_back`` from each stator and ``<link>_foot`` from each link that has one."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = design.rootComponent
    out = {}
    for i in range(root.occurrences.count):
        occ = root.occurrences.item(i)
        a = occ.attributes.itemByName(GROUP, "part")
        if a is None:
            continue
        kind, _, name = a.value.partition(":")
        wanted = {"stator": ("mount", "out", "back"), "link": ("foot",)}.get(kind, ())
        t = occ.transform2
        for pname in wanted:
            cp = occ.component.constructionPoints.itemByName(pname)
            if cp is None:
                continue
            p = cp.geometry.copy()
            p.transformBy(t)
            out[f"{name}_{pname}"] = [round(c * 10.0, 5) for c in p.asArray()]
    return out


def frames(plan, design=None):
    """Where every frame of the part list is now, in the root component: ``{name: [origin (mm), x axis, z axis]}``
    as nine numbers, read from the joint origins of that name in the links and the accessories."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = design.rootComponent
    wanted = _framed(plan)
    out = {}
    for i in range(root.occurrences.count):
        occ = root.occurrences.item(i)
        a = occ.attributes.itemByName(GROUP, "part")
        if a is None or a.value not in wanted:
            continue
        t = occ.transform2
        for frame in wanted[a.value]:
            fname = frame["name"]
            jo = occ.component.jointOrigins.itemByName(fname)
            if jo is None:
                continue
            m = jo.transform.copy()
            m.transformBy(t)
            o, x, _, z = m.getAsCoordinateSystem()
            out[fname] = [round(c * 10.0, 5) for c in o.asArray()] + [round(c, 9) for c in x.asArray() + z.asArray()]
    return out


def _frames_apart(got, want):
    """Largest distance between the origins (mm) and largest angle between the axes (degrees) of two sets of
    frames, each with the frame it belongs to, and the names of the frames ``got`` lacks."""
    far, where, turn, turned = 0.0, "", 0.0, ""
    missing = [n for n in want if n not in got]
    for n, w in want.items():
        if n not in got:
            continue
        g = got[n]
        dist = math.dist(g[:3], w[:3])
        if dist > far:
            far, where = dist, n
        for k in (3, 6):
            (a, b, c), (d, e, f) = g[k : k + 3], w[k : k + 3]
            # from the cross product too: near 0 degrees the arc cosine of the dot product alone loses half the digits
            cross = math.hypot(b * f - c * e, c * d - a * f, a * e - b * d)
            angle = math.degrees(math.atan2(cross, a * d + b * e + c * f))
            if angle > turn:
                turn, turned = angle, n
    return far, where, turn, turned, missing


def check(plan, design=None, log=print):
    """Activate every configuration row in turn and compare the key points and the frames with the part list's.
    Returns ``{row: [largest distance of a key point in mm, the point it belongs to, key points found, key points
    missing]}``; where the part list has frames, three more entries follow: frames found, the largest distance of
    a frame's origin in mm and the largest angle of a frame's axis in degrees."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    result = {}
    top = design.configurationTopTable if design.isConfiguredDesign else None
    for c in plan["configurations"]:
        if top is not None:
            row = None
            for i in range(top.rows.count):
                if top.rows.item(i).name == c["name"]:
                    row = top.rows.item(i)
            if row is None:
                continue
            row.activate()
        elif c is not plan["configurations"][0]:
            break
        got = keypoints(design)
        worst, where = 0.0, ""
        missing = [n for n in c["expect"] if n not in got]
        for n, want in c["expect"].items():
            if n in got:
                dist = math.dist(got[n], want)
                if dist > worst:
                    worst, where = dist, n
        result[c["name"]] = [round(worst, 5), where, len(c["expect"]) - len(missing), missing]
        found = len(c["expect"]) - len(missing)
        tail = f", missing {missing}" if missing else ""
        if c.get("frames"):
            far, at, turn, turned, lacking = _frames_apart(frames(plan, design), c["frames"])
            result[c["name"]] += [len(c["frames"]) - len(lacking), round(far, 5), round(turn, 5)]
            tail += "; {} frames, largest distance {:.5f} mm ({}), largest angle {:.5f} deg{}".format(
                len(c["frames"]) - len(lacking), far, at, turn, f" ({turned})" if turned else ""
            )
            if lacking:
                tail += f", missing {lacking}"
        log(f"{c['name']:<24s} {found} points, largest distance {worst:.5f} mm ({where}){tail}")
    if top is not None:
        top.rows.item(0).activate()
    return result


def parameters(design=None):
    """The user parameters of the active design: ``{name: {"expression", "value", "unit"}}``, value in its unit."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    um = design.unitsManager
    out = {}
    for i in range(design.userParameters.count):
        p = design.userParameters.item(i)
        unit = p.unit
        value = (
            um.convert(
                p.value,
                um.internalUnits if unit not in ("deg", "kg", "") else {"deg": "rad", "kg": "kg", "": ""}[unit],
                unit,
            )
            if unit
            else p.value
        )
        out[p.name] = {"expression": p.expression, "value": round(value, 9), "unit": unit}
    return out


def export(design=None, rows="active"):
    """What the way back to MuJoCo needs: the user parameters and the key points of the active configuration row
    (``rows="active"``) or of every row (``rows="all"``). A design without configurations has one row, "design"."""
    design = design or adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    out = {"schema": 1, "robot": robot_name(design), "units": {"length": "mm", "angle": "deg"}, "rows": {}}
    source = design.rootComponent.attributes.itemByName(GROUP, "source")
    if source is not None:  # the robot file the add-in built this design from
        out["source"] = source.value

    def read():
        return {"parameters": {n: p["value"] for n, p in parameters(design).items()}, "keypoints": keypoints(design)}

    top = design.configurationTopTable if design.isConfiguredDesign else None
    if top is None:
        out["active"] = "design"
        out["rows"]["design"] = read()
        return out
    active = top.activeRow
    out["active"] = active.name
    if rows == "all":
        for i in range(top.rows.count):
            row = top.rows.item(i)
            row.activate()
            out["rows"][row.name] = read()
        active.activate()
    else:
        out["rows"][active.name] = read()
    return out


def dump(obj):
    return json.dumps(obj, ensure_ascii=False, indent=1)
