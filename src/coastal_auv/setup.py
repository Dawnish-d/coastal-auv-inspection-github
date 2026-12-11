from setuptools import setup, find_packages
from pathlib import Path
assets=[]
for folder in ['launch','config','worlds','models']:
 for directory in [Path(folder), *[p for p in Path(folder).rglob('*') if p.is_dir()]]:
  files=[str(p) for p in directory.iterdir() if p.is_file()]
  if files: assets.append(('share/coastal_auv/'+str(directory),files))
setup(name='coastal_auv',version='0.1.0',packages=find_packages(),data_files=[('share/ament_index/resource_index/packages',['resource/coastal_auv']),('share/coastal_auv',['package.xml']),*assets],entry_points={'console_scripts':[f'{name} = coastal_auv.{name}:main' for name in ['controller','mission','perception','panel','safety_map']]})
