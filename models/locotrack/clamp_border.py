"""Rewrites each GridSample with border padding as a clamp of the grid and zero padding.

The output is the same. Some engines, rten among them, have zero padding only.
"""
import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


def clamp_border(path):
    """Changes the file in place. Returns the number of samplers that were changed."""
    model = onnx.load(path)
    graph, nodes, count = model.graph, [], 0
    for node in graph.node:
        attrs = {a.name: helper.get_attribute_value(a) for a in node.attribute}
        if node.op_type == "GridSample" and attrs.get("padding_mode") == b"border":
            # The limits below hold for align_corners = 0 only.
            assert not attrs.get("align_corners", 0)
            v = lambda s: f"border{count}_{s}"
            # The outermost pixel centers of a side of n pixels lie at -(1 - 1/n) and 1 - 1/n.
            nodes += [
                helper.make_node("Shape", [node.input[0]], [v("shape")]),
                helper.make_node("Gather", [v("shape"), "border_width_height"], [v("size")], axis=0),
                helper.make_node("Cast", [v("size")], [v("float")], to=TensorProto.FLOAT),
                helper.make_node("Div", ["border_one", v("float")], [v("half")]),
                helper.make_node("Sub", ["border_one", v("half")], [v("high")]),
                helper.make_node("Neg", [v("high")], [v("low")]),
                helper.make_node("Max", [node.input[1], v("low")], [v("above")]),
                helper.make_node("Min", [v("above"), v("high")], [v("grid")]),
            ]
            node.input[1] = v("grid")
            for a in node.attribute:
                if a.name == "padding_mode":
                    a.s = b"zeros"
            count += 1
        nodes.append(node)
    if count:
        graph.initializer.extend([
            numpy_helper.from_array(np.array([3, 2], np.int64), "border_width_height"),
            numpy_helper.from_array(np.array(1.0, np.float32), "border_one"),
        ])
        del graph.node[:]
        graph.node.extend(nodes)
        onnx.checker.check_model(model)
        onnx.save(model, path)
    return count
