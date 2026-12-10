"""Lee campos y balances del caso OpenFOAM en formato nativo ASCII."""
import json
from pathlib import Path
import re
import sys

import numpy as np
from caso_foam import CP, FAN, DUCT, RHO, NU, PR, PRT


def parse(text, key, number):
    entry = re.search(rf"\b{key}\s+(uniform|nonuniform)\s+([^;]+);", text, re.S)
    if entry is None:
        return None
    mode, content = entry.groups()
    if mode == "uniform":
        flat = np.fromstring(content.translate(str.maketrans({"(": " ", ")": " "})),
                            sep=" ")
        return np.broadcast_to(flat, (number,len(flat))).squeeze()
    left, right = content.find("("),content.rfind(")")
    if left < 0:
        raise ValueError(f"Lista inválida para {key}.")
    count = int(content[:left].split()[-1])
    data = np.fromstring(content[left+1:right].replace("("," ").replace(")"," "), sep=" ")
    assert count == number and len(data) in (count,3*count)
    return data.reshape(count,-1).squeeze()


def lista(path, dtype=float):
    text = path.read_text()
    match = re.search(r"\n\s*(\d+)\s*\(\s*(.*?)\n\)",text,re.S)
    count, content = match.groups()
    data = np.fromstring(content.replace("("," ").replace(")"," "),sep=" ",dtype=dtype)
    return data.reshape(int(count),-1).squeeze()


def patch(name, text):
    match = re.search(rf"\b{name}\s*\{{([^}}]+)\}}",text,re.S)
    if not match:
        raise ValueError(f"Parche ausente: {name}")
    return match[1]


def resumen(case, step=None):
    last = case/str(step) if step is not None else max(
        (f for f in case.iterdir() if f.is_dir() and f.name.isdigit()),key=lambda p:int(p.name))
    c = last.joinpath("C").read_text()
    n = int(re.search(r"internalField\s+nonuniform\s+List<vector>\s+(\d+)",c)[1])
    fields = {}
    texts = {}
    for name in ("C","p","U","theta","nut","phi"):
        texts[name] = (last / name).read_text()
        if name != "phi":
            fields[name] = parse(texts[name],"internalField",n)
    poly = case/"constant/polyMesh"
    owner = lista(poly/"owner",int)
    boundary = (poly/"boundary").read_text()
    slices = {}
    for side in ("inlet","outlet","hot","wall"):
        b = patch(side,boundary)
        count = int(re.search(r"nFaces\s+(\d+);",b)[1])
        start = int(re.search(r"startFace\s+(\d+);",b)[1])
        slices[side] = slice(start,start+count)
    ans = {"celdas": n,"iteraciones":int(last.name)}
    energy = {}
    for side in ("inlet","outlet"):
        owners = owner[slices[side]]
        count = len(owners)
        phi = parse(patch(side,texts["phi"]),"value",count)
        theta = parse(patch(side,texts["theta"]),"value",count)
        if theta is None:
            theta = fields["theta"][owners]
        pu = parse(patch(side,texts["p"]),"value",count)
        if pu is None:
            pu = fields["p"][owners]
        ans[f"q_{side}_L_s"] = float(np.sum(phi)*1000)
        ans[f"p_{side}_Pa"] = float(np.average(pu,weights=np.abs(phi))*RHO)
        energy[side] = float(np.dot(phi,theta)*RHO*CP)
    q = -ans["q_inlet_L_s"]*.001
    a = (DUCT["abertura_entrada_mm"]*.001)**2
    af = np.pi*(FAN["diametro_aire_mm"]*.001)**2/4
    ans["delta_p_ducto_Pa"] = ans["p_inlet_Pa"] - ans["p_outlet_Pa"] + .5*RHO*(q/a)**2
    ans["delta_p_rejillas_Pa"] = DUCT["factor_perdida_rejillas_entrada_y_salida"]*.5*RHO*(q/af)**2
    ans["delta_p_total_Pa"] = ans["delta_p_ducto_Pa"] + ans["delta_p_rejillas_Pa"]
    ans["residuo_volumetrico_pct"] = abs(ans["q_outlet_L_s"]+ans["q_inlet_L_s"])/(-ans["q_inlet_L_s"])*100
    ans["UA_convectivo_W_K"] = sum(energy.values())
    points=lista(poly/"points")
    raw=(poly/"faces").read_text()
    faces=np.array([list(map(int,m.split())) for m in re.findall(r"^4\(([^)]+)\)",raw,re.M)])
    assert len(faces)==len(owner)
    diff={}
    for side, target in (("inlet",0.),("hot",1.)):
        region=slices[side]
        corners=points[faces[region]]
        diagonal1=corners[:,2]-corners[:,0]
        diagonal2=corners[:,3]-corners[:,1]
        normals=.5*np.cross(diagonal1,diagonal2)
        areas=np.linalg.norm(normals,axis=1)
        center=corners.mean(axis=1)
        cells=owner[region]
        distance=np.abs(np.einsum("ij,ij->i",center-fields["C"][cells],normals/areas[:,None]))
        nut=parse(patch(side,texts["nut"]),"value",len(cells))
        if nut is None:
            nut=fields["nut"][cells]
        diff[side]=float(np.dot(areas/distance*(NU/PR+nut/PRT),target-fields["theta"][cells])*RHO*CP)
    ans["UA_por_pared_W_K"]=diff["hot"]
    ans["UA_difusion_entrada_W_K"]=diff["inlet"]
    ans["error_balance_termico_pct"]=100*abs(sum(diff.values())-ans["UA_convectivo_W_K"])/diff["hot"]

    ans["theta_min"] = float(fields["theta"].min())
    ans["theta_max"] = float(fields["theta"].max())
    ans["v_pico_m_s"] = float(np.max(np.linalg.norm(fields["U"],axis=1)))
    return ans, fields


if __name__ == "__main__":
    path = Path(sys.argv[1])
    rows, fields = resumen(path)
    print(json.dumps(rows))
    if len(sys.argv)>2:
        np.savez_compressed(sys.argv[2],**fields)
