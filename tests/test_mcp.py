"""The MCP server: its tools as plain functions, and one session over standard input and output."""

import asyncio
import csv
import json
import sys

import pytest

from robot_bones import SpecError, load_spec, mcp_server


def test_docs_are_listed_in_both_languages():
    en = [entry["page"] for entry in mcp_server.list_docs("en")]
    zh = [entry["page"] for entry in mcp_server.list_docs("zh")]
    assert en == zh
    assert {"index", "user/quickstart", "agents/using", "developer/architecture"} <= set(en)
    assert not any(page.startswith("apidocs") for page in en)
    with pytest.raises(ValueError, match="language"):
        mcp_server.list_docs("fr")


def test_read_doc_returns_the_page():
    text = mcp_server.read_doc("user/fusion")
    assert text.startswith("# Autodesk Fusion")
    assert mcp_server.read_doc("user/fusion.md", "zh").startswith("# Autodesk Fusion")
    with pytest.raises(ValueError, match="no page"):
        mcp_server.read_doc("../pyproject")


def test_search_finds_the_page_for_a_task():
    hits = mcp_server.search_docs("fusion export key points")
    assert hits and hits[0]["page"] == "user/fusion"
    assert {"page", "title", "section", "score", "excerpt"} <= set(hits[0])
    assert mcp_server.search_docs("站立测试", "zh")[0]["page"] in {"user/python", "user/troubleshooting", "glossary"}
    assert len(mcp_server.search_docs("motor", limit=3)) == 3
    assert mcp_server.search_docs("  ") == []


def test_python_api_gives_signatures_and_docstrings():
    names = mcp_server.python_api()["names"]
    assert {"Design", "RobotSpec", "write_designs"} <= set(names)
    design = mcp_server.python_api("Design")
    assert (
        design["kind"] == "class"
        and "sample" in design["members"]
        and "spread" in design["members"]["sample"]["signature"]
    )
    assert "seed" in mcp_server.python_api("Design.sample")["doc"]
    assert "from_fusion" in mcp_server.python_api("robot_bones.fusion")["members"]
    with pytest.raises(ValueError):
        mcp_server.python_api("Design._with")
    with pytest.raises(ValueError):
        mcp_server.python_api("no_such_name")


def test_robots_are_listed_and_described():
    robots = {entry["name"]: entry for entry in mcp_server.list_robots()}
    assert robots["asimpledog"]["ndof"] == 16 and len(robots["asimpledog"]["presets"]) == 8
    assert not any("error" in entry for entry in robots.values())
    dog = mcp_server.describe_robot("asimpledog", preset="circular_030")
    assert dog["ndof"] == 12
    thigh = next(p for p in dog["parameters"] if p["name"] == "thigh_len")
    assert thigh["value"] == 196.5 and thigh["independent"] and thigh["unit"] == "mm"
    assert dog["motors"]["rs06"]["geometry_mm"]["d_body"] == 88.0
    assert sum(joint["locked"] for joint in dog["joints"]) == 4


def test_build_robot_writes_the_files(tmp_path):
    result = mcp_server.build_robot("asimpledog", str(tmp_path), params={"thigh_len": 220}, keypoints=True)
    assert set(result["files"]) == {"mjcf", "urdf", "actuators"}
    assert all((tmp_path / name).is_file() for name in ("asimpledog.xml", "asimpledog.urdf"))
    assert result["ndof"] == 16 and len(result["joints"]) == 16
    assert "FL_hfe_mount" in result["keypoints"]
    with pytest.raises(SpecError, match="unknown parameter"):
        mcp_server.build_robot("asimpledog", str(tmp_path), params={"thigh": 220})


def test_sample_designs_writes_a_batch(tmp_path):
    result = mcp_server.sample_designs(
        "go2", str(tmp_path / "batch"), n=3, only=["calf_z", "calf_foot_z"], urdf=False, stand_seconds=0
    )
    assert result["count"] == 4 and not result["failed"]
    assert result["varied"] == ["calf_z", "calf_foot_z"]
    with open(result["params_csv"], newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 4 and {"calf_z", "calf_foot_z", "mass_kg"} <= set(rows[0])
    with pytest.raises(SpecError, match="cannot be varied"):
        mcp_server.sample_designs("go2", str(tmp_path / "bad"), n=1, only=["thigh_len"])


def test_fusion_scripts_and_reading_an_export(tmp_path, fake_export):
    made = mcp_server.fusion_scripts("asimpledog", str(tmp_path), variants=2)
    assert made["rows"][:2] == ["home", "zero"] and len(made["rows"]) == 12
    assert (tmp_path / "asimpledog_build" / "plan.json").is_file()
    assert (tmp_path / "robot_export" / "robot_export.py").is_file()
    assert made["warnings"] == []

    export = tmp_path / "export.json"
    export.write_text(json.dumps(fake_export(load_spec("asimpledog"), {"thigh_len": 210.0})), encoding="utf-8")
    read = mcp_server.read_fusion_export(str(export))
    assert read["robot"] == "asimpledog"
    home = next(row for row in read["rows"] if row["name"] == "home")
    assert home["params"] == {"thigh_len": 210.0}
    assert home["largest_distance_mm"] < 1e-6 and home["keypoints"] == 52


def test_a_session_over_stdio(tmp_path):
    pytest.importorskip("mcp")
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client

    async def session():
        server = StdioServerParameters(command=sys.executable, args=["-m", "robot_bones", "mcp"])
        async with stdio_client(server) as (read, write):
            async with ClientSession(read, write) as client:
                await client.initialize()
                tools = {tool.name: tool for tool in (await client.list_tools()).tools}
                page = await client.call_tool("read_doc", {"page": "agents/using"})
                built = await client.call_tool(
                    "build_robot", {"robot": "motor_demo", "output_dir": str(tmp_path), "urdf": False}
                )
                wrong = await client.call_tool("describe_robot", {"robot": "no_such_robot"})
                return tools, page, built, wrong

    tools, page, built, wrong = asyncio.run(session())
    assert set(tools) == {tool.__name__ for tool in (*mcp_server.READ_TOOLS, *mcp_server.WRITE_TOOLS)}
    assert tools["search_docs"].annotations.read_only_hint is True
    assert tools["build_robot"].annotations.read_only_hint is False
    assert "language" in tools["read_doc"].input_schema["properties"]
    assert page.content[0].text.startswith("# Use the package")
    assert json.loads(built.content[0].text)["ndof"] == 1 and (tmp_path / "motor_demo.xml").is_file()
    assert wrong.is_error and "no_such_robot" in wrong.content[0].text
