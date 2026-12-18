"""Local CAD endpoints. The STL returned here is also the viewer's input."""

import json

from flask import Blueprint, Response, current_app, jsonify, request

from .printing import BUILD, CATALOG, design_part

parts = Blueprint("parts", __name__)


@parts.get("/designer")
def designer():
    return current_app.send_static_file("designer.html")


@parts.get("/api/parts")
def templates():
    return Response(
        json.dumps({"bed_mm": BUILD, "catalog": CATALOG}), mimetype="application/json"
    )


@parts.post("/api/parts/stl")
def generate():
    data = request.get_json()
    try:
        if not isinstance(data, dict) or not isinstance(
            data.get("dimensions", {}), dict
        ):
            raise TypeError("Provide the part and dimensions as JSON")
        model = design_part(data.get("part"), data.get("dimensions", {}))
    except (ValueError, TypeError, ArithmeticError, RuntimeError) as error:
        return jsonify(error=str(error)), 422
    return Response(
        model.stl,
        mimetype="model/stl",
        headers={
            "Content-Disposition": f'attachment; filename="pyuav-{model.part}.stl"',
            "X-Print-Info": json.dumps(model.info),
            "Cache-Control": "no-store",
        },
    )
