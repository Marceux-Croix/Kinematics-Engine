"""Exports LocoTrack at 384x512 to two ONNX files and checks them.

Usage: export.py {small,base}
features.onnx: one picture -> the feature maps of both pyramid levels.
head.onnx: the maps of T pictures and N points on picture 0 -> places and logits.
"""
import os, sys
import numpy as np
import onnx
import onnxruntime as ort
import torch
import torch.nn.functional as F
from onnx import TensorProto, helper, numpy_helper

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from clamp_border import clamp_border

HOME = os.path.expanduser("~")
sys.path.insert(0, f"{HOME}/src/locotrack/locotrack_pytorch")
from models import utils
from models.locotrack_model import LocoTrack, QueryFeatures, FeatureGrids

H, W, TRAIN = 384, 512, 256
MAPS = ["low256", "high256", "low384", "high384", "top384"]


class Features(torch.nn.Module):
    """Their get_feature_grids for one picture; the unused 'highest' map at 256 is left out."""

    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, picture):  # 1,3,384,512 in [-1,1]
        video = picture.permute(0, 2, 3, 1)[:, None]
        grids = self.model.get_feature_grids(video, False, [(TRAIN, TRAIN), (H, W)])
        return grids.lowres[0][0], grids.hires[0][0], grids.lowres[1][0], grids.hires[1][0], grids.highest[1][0]


def sample(grid, places):
    """Their map_coordinates_3d at time 0: grid H,W,C; places M,2 as (y,x). Border padding."""
    h, w = grid.shape[0], grid.shape[1]
    where = 2 * places / torch.tensor([h, w], dtype=places.dtype) - 1
    where = where.flip(-1)[None, None]
    out = F.grid_sample(grid.permute(2, 0, 1)[None], where, mode="bilinear", align_corners=False, padding_mode="border")
    return out[0, :, 0].T


def query(grid, points):
    """Features at each point of picture 0 and in the 7x7 places around it."""
    h, w = grid.shape[1], grid.shape[2]
    at = points.flip(-1) * torch.tensor([h / H, w / W], dtype=points.dtype)  # N,2 (y,x)
    offsets = torch.arange(-3, 4, dtype=points.dtype)
    x, y = torch.meshgrid(offsets, offsets, indexing="xy")
    around = torch.stack([y, x], -1).reshape(-1, 2)
    found = sample(grid[0], (at[:, None] + around[None]).reshape(-1, 2))
    support = found.reshape(1, points.shape[0], 7, 7, grid.shape[3])
    return support[:, :, 3, 3, :], support


class Head(torch.nn.Module):
    """Their get_query_features and estimate_trajectories, for points on picture 0."""

    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, low256, high256, low384, high384, top384, points):  # points N,2 (x,y) in 512x384
        m = self.model
        first_low, _ = query(low256, points)
        first_high, _ = query(high256, points)
        low, low_s = query(low384, points)
        high, high_s = query(high384, points)
        top, top_s = query(top384, points)
        start = points * torch.tensor([TRAIN / W, TRAIN / H], dtype=points.dtype)
        shape = (1, low256.shape[0], TRAIN, TRAIN, 3)
        places, occlusion, distance, cost = m.tracks_from_cost_volume(
            first_low, first_high, low256[None], high256[None], None, im_shp=shape
        )
        # The point itself on picture 0, as their code puts it.
        places = torch.cat([start[None, :, None], places[:, :, 1:]], 2)
        memory = None
        for i in range(m.num_pips_iter):
            places, occlusion, distance, memory, _ = m.refine_pips(
                [high, low, top], [high_s, low_s, top_s], None,
                [high384[None], low384[None], top384[None]],
                places, occlusion, distance, orig_hw=(TRAIN, TRAIN), last_iter=memory,
                mixer_iter=i, resize_hw=(H, W), cost_volume=cost,
            )
        tracks = places * torch.tensor([W / TRAIN, H / TRAIN], dtype=places.dtype)
        return tracks[0], occlusion[0], distance[0]


def halve(path):
    """Stores float weights as fp16; a Cast gives fp32 back when the file is loaded."""
    model = onnx.load(path)
    graph, casts, kept = model.graph, [], []
    for init in graph.initializer:
        value = numpy_helper.to_array(init)
        if value.dtype == np.float32 and value.size >= 64 and np.abs(value).max() < 6e4:
            name = init.name
            kept.append(numpy_helper.from_array(value.astype(np.float16), name + "_f16"))
            casts.append(helper.make_node("Cast", [name + "_f16"], [name], to=TensorProto.FLOAT))
        else:
            kept.append(init)
    del graph.initializer[:]
    graph.initializer.extend(kept)
    nodes = casts + list(graph.node)
    del graph.node[:]
    graph.node.extend(nodes)
    onnx.checker.check_model(model)
    onnx.save(model, path)


def session(path):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    return ort.InferenceSession(path, options, providers=["CPUExecutionProvider"])


def pictures(name, indices, gray=False):
    """Pictures of a set as the model takes them: T,3,384,512 in [-1,1]."""
    out = []
    with open(f"{HOME}/data/{name}.rgb", "rb") as f:
        for index in indices:
            f.seek(index * 1280 * 720 * 3)
            rgb = np.frombuffer(f.read(1280 * 720 * 3), np.uint8).reshape(720, 1280, 3)
            if gray:
                value = np.rint(rgb @ np.array([0.30, 0.59, 0.11], np.float32)).astype(np.uint8)
                rgb = np.repeat(value[..., None], 3, axis=2)
            picture = torch.from_numpy(rgb.copy()).permute(2, 0, 1)[None].float()
            out.append(F.interpolate(picture, (H, W), mode="bilinear", align_corners=False, antialias=True))
    return torch.cat(out) / 255.0 * 2 - 1


def run_split(features, head, video, points, chunk=64):
    maps = [features.run(None, {"picture": video[t : t + 1].numpy()}) for t in range(len(video))]
    stacked = {n: np.concatenate([m[i] for m in maps]) for i, n in enumerate(MAPS)}
    parts = [head.run(None, {**stacked, "points": points[s : s + chunk]}) for s in range(0, len(points), chunk)]
    return [np.concatenate([p[i] for p in parts]) for i in range(3)]


def score(occlusion, distance):
    sig = lambda v: 1 / (1 + np.exp(-v))
    return (1 - sig(occlusion)) * (1 - sig(distance))


def main():
    size = sys.argv[1]
    torch.set_num_threads(4)
    torch.set_grad_enabled(False)
    state = torch.load(f"{HOME}/w/locotrack_{size}.ckpt", map_location="cpu", weights_only=True)["state_dict"]
    model = LocoTrack(model_size=size)
    model.load_state_dict({k.replace("model.", ""): v for k, v in state.items()})
    model.eval()
    out = f"{HOME}/onnx/{size}"
    os.makedirs(out, exist_ok=True)

    features, head = Features(model), Head(model)
    video = pictures("b-so101-plain", [0, 1, 2])
    maps = [features(video[t : t + 1]) for t in range(3)]
    stacked = tuple(torch.cat([m[i] for m in maps]) for i in range(5))
    points = torch.tensor([[100.0 + 17 * i, 90.0 + 9 * i] for i in range(12)])
    torch.onnx.export(features, (video[:1],), f"{out}/features.onnx", opset_version=17, dynamo=False,
                      input_names=["picture"], output_names=MAPS)
    dynamic = {name: {0: "T"} for name in MAPS}
    dynamic["points"] = {0: "N"}
    dynamic.update({"tracks": {0: "N", 1: "T"}, "occlusion": {0: "N", 1: "T"}, "expected_dist": {0: "N", 1: "T"}})
    torch.onnx.export(head, (*stacked, points), f"{out}/head.onnx", opset_version=17, dynamo=False,
                      input_names=[*MAPS, "points"], output_names=["tracks", "occlusion", "expected_dist"],
                      dynamic_axes=dynamic)
    for name in ("features", "head"):
        full = os.path.getsize(f"{out}/{name}.onnx")
        os.replace(f"{out}/{name}.onnx", f"{out}/{name}.fp32.onnx")
        onnx.save(onnx.load(f"{out}/{name}.fp32.onnx"), f"{out}/{name}.onnx")
        halve(f"{out}/{name}.onnx")
        clamp_border(f"{out}/{name}.onnx")
        print(f"{size} {name}: fp32 {full / 1e6:.1f} MB, fp16 {os.path.getsize(f'{out}/{name}.onnx') / 1e6:.1f} MB")

    # Parity on real pictures, with T and N other than those of the export.
    for name, frames in (("b-so101-plain", [0, 1, 2, 3, 4, 5]), ("b-cr10-gripper-shelf", [0, 6, 7, 8, 9, 10, 11, 12]), ("b-so101-desk", [0, 30])):
        import json
        meta = json.load(open(f"{HOME}/data/{name}.json"))
        pts = (np.array(meta["points"]) * [W / 1280, H / 720]).astype(np.float32)
        video = pictures(name, frames)
        query_points = torch.tensor(np.c_[np.zeros(len(pts)), pts[:, 1], pts[:, 0]]).float()
        ref = model(video.permute(0, 2, 3, 1)[None], query_points[None])
        ref = [ref[k][0].numpy() for k in ("tracks", "occlusion", "expected_dist")]
        for suffix, fs, hs in ((".fp32", ".fp32", ".fp32"), ("", "", ""), (" fp16 features only", "", ".fp32"), (" fp16 head only", ".fp32", "")):
            got = run_split(session(f"{out}/features{fs}.onnx"), session(f"{out}/head{hs}.onnx"), video, pts)
            moved = np.linalg.norm((got[0] - ref[0]) * [1280 / W, 720 / H], axis=-1)
            a, b = score(got[1], got[2]), score(ref[1], ref[2])
            print(f"parity {size}{suffix or ' fp16'} {name} T={len(frames)} N={len(pts)}: place max {moved.max():.4f} px "
                  f"(99.9% {np.quantile(moved, 0.999):.4f}) at 1280x720, score max {np.abs(a - b).max():.4f}, "
                  f"on seen points: max {moved[b > 0.5].max():.3f}, 99.9% {np.quantile(moved[b > 0.5], 0.999):.3f}, over 0.5 px {100 * (moved[b > 0.5] > 0.5).mean():.3f}%, "
                  f"seen changed at 0.5: {int(((a > 0.5) != (b > 0.5)).sum())} of {a.size}", flush=True)


main()
