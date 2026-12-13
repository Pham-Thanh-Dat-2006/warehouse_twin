"""Bake mesh lettering for AGV plates and cargo labels; no runtime font dependency."""
import json
from pathlib import Path
from build_factory_sign import vector_text_mesh
labels={text:vector_text_mesh(text,1.) for text in [*(f'{i:02}' for i in range(1,11)),'SIM-RAW','SIM-FG','SR-L']}
output=Path(__file__).resolve().parents[1]/'config/agv_label_meshes.json'
output.write_text(json.dumps(labels,separators=(',',':'))+'\n')
print(output)
