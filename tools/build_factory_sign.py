"""Bake vector lettering; runtime USD generation needs no font/plotting packages."""
import json
from pathlib import Path
import numpy as np
from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from matplotlib.path import Path as Outline
from matplotlib.tri import Triangulation

def vector_text_mesh(text,width):
    path=TextPath((0,0),text,size=1,prop=FontProperties(family='DejaVu Sans',weight='bold'))
    contours=path.to_polygons()
    # Dense outline edges keep Delaunay triangles from cutting across counters.
    points=[]
    for polygon in contours:
        for a,b in zip(polygon,polygon[1:]):
            count=max(1,int(np.ceil(np.linalg.norm(b-a)/.025)))
            points.extend(a+(b-a)*t/count for t in range(count))
    points=np.unique(np.round(points,8),axis=0)
    triangles=Triangulation(points[:,0],points[:,1]).triangles

    def inside(samples):
        result=np.zeros(len(samples),dtype=bool)
        for polygon in contours:
            result ^= Outline(polygon).contains_points(samples)
        return result

    vertices=points[triangles]
    keep=inside(vertices.mean(axis=1))
    # Inset edge samples avoid ambiguous points exactly on a font outline.
    for a,b in ((0,1),(1,2),(2,0)):
        samples=(vertices[:,a]+vertices[:,b])*.499+vertices.mean(axis=1)*.002
        keep &= inside(samples)
    triangles=triangles[keep]
    lo=points.min(axis=0);hi=points.max(axis=0);mid=(lo+hi)/2
    points=(points-mid)*(width/(hi[0]-lo[0]))
    return {'text':text,'points':np.round(points,6).tolist(),'triangles':triangles.tolist()}

if __name__=='__main__':
    mesh=vector_text_mesh('SR-L Tech Lab',26)
    output=Path(__file__).resolve().parents[1]/'config/factory_sign_mesh.json'
    output.write_text(json.dumps(mesh,separators=(',',':'))+'\n')
    print(f'{output}: {len(mesh["points"])} vertices, {len(mesh["triangles"])} triangles')
