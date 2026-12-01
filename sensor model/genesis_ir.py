"""Initial HeRo IR model: live Genesis collision meshes, CPU optical queries.

No changes to Genesis internals. Physics collisions stay active; only the owning
robot is omitted from optical queries. Single unbatched rigid scene supported.
"""
from pathlib import Path
import hashlib
import json
import numpy as np
import trimesh


def as_numpy(value):
    return value.detach().cpu().numpy() if hasattr(value,'detach') else np.asarray(value)


def rotation_from_quat(quat):
    w,x,y,z=np.asarray(quat,dtype=float).reshape(4)
    norm=np.linalg.norm([w,x,y,z])
    if not np.isfinite(norm) or norm==0:raise ValueError('Invalid link quaternion')
    w,x,y,z=np.array([w,x,y,z])/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


class InitialIRModel:
    def __init__(self,model_dir=None):
        self.path=Path(model_dir) if model_dir else Path(__file__).parent/'data/initial-ir-v1'
        self.config=json.loads((self.path/'config.json').read_text())
        for name,checksum in self.config['sha256'].items():
            if hashlib.sha256((self.path/name).read_bytes()).hexdigest()!=checksum:
                raise ValueError(f'Frozen sensor artifact changed: {name}')
        table=np.genfromtxt(self.path/'per-ray-response.csv',delimiter=',',names=True)
        pattern=np.genfromtxt(self.path/'rays.csv',delimiter=',',names=True)
        self.knots=table['distance_mm'];self.kernel=table['fitted_per_ray_response']
        self.directions=np.column_stack([pattern[k] for k in ['ux','uy','uz']])
        self.weights=pattern['normalized_weight']
        if len(self.directions)!=256:raise ValueError('Expected frozen 256-ray pattern')
        np.testing.assert_allclose(np.linalg.norm(self.directions,axis=1),1,atol=1e-12)
        np.testing.assert_allclose(self.weights.sum(),1,atol=1e-12)
        if np.any(self.kernel<0) or np.any(np.diff(self.knots)<=0):raise ValueError('Invalid fitted table')

    def response(self,distances_m,incidence_cosines):
        d=np.asarray(distances_m)*1000
        cosine=np.asarray(incidence_cosines)
        if d.shape!=(256,) or cosine.shape!=(256,):raise ValueError('Expected 256 hits')
        finite=np.isfinite(d)
        if np.any(np.isnan(d)) or np.any(d<0) or not np.all(np.isfinite(cosine)):
            raise ValueError('Invalid hit data')
        close=finite&(d<self.knots[0])
        valid=finite&(d>=self.knots[0])&(d<=self.knots[-1])
        contribution=np.zeros(256)
        contribution[valid]=self.weights[valid]*np.interp(d[valid],self.knots,self.kernel)*np.clip(cosine[valid],0,1)
        # Never turn an undefined close measurement into a usable clear-space signal.
        signal=None if close.any() else float(contribution.sum())
        status='too_close_unsupported' if close.any() else ('signal' if np.any(contribution>0) else 'no_detection')
        return dict(relative_signal=signal,status=status,contributing_rays=int(np.count_nonzero(contribution)),
            too_close_rays=int(close.sum()),beyond_range_rays=int(np.count_nonzero(finite&(d>self.knots[-1]))),
            missed_rays=int((~finite).sum()),contributions=contribution)


class GenesisIRBank:
    """Attach 256-ray optical queries to all eight retained URDF sensor links.

    Construct after scene.build(). Call read() after stepping or moving entities.
    Readings are on demand; this class does not impose firmware update timing.
    """
    def __init__(self,scene,robot,sensor_config,model=None):
        if scene.sim.n_envs!=0:raise ValueError('Initial IR bank supports one unbatched scene only')
        self.scene,self.robot=scene,robot
        self.model=model or InitialIRModel()
        self.sensors=[(s['reference'],robot.get_link(s['frame'])) for s in sensor_config['sensors']]
        if len(self.sensors)!=8:raise ValueError('Expected eight retained sensor links')

    def _collision_mesh(self):
        vertices=[];faces=[];owners=[];offset=0
        for geom in self.scene.sim.rigid_solver.geoms:
            if geom.entity is self.robot:continue
            v=np.asarray(as_numpy(geom.get_verts()),dtype=float)
            f=np.asarray(geom.init_faces,dtype=np.int64)
            if v.ndim!=2:raise ValueError('Batched collision geometry is unsupported')
            if len(f)==0:continue
            if not np.all(np.isfinite(v)):raise ValueError('Nonfinite collision geometry')
            vertices.append(v);faces.append(f+offset);offset+=len(v)
            owners.extend([int(geom.idx)]*len(f))
        if not faces:return None,np.empty(0,dtype=int)
        return trimesh.Trimesh(vertices=np.concatenate(vertices),faces=np.concatenate(faces),process=False),np.array(owners)

    def read(self,diagnostics=False):
        mesh,owners=self._collision_mesh()
        origins=[];directions=[]
        for _,link in self.sensors:
            origin=as_numpy(link.get_pos()).reshape(3)
            rotation=rotation_from_quat(as_numpy(link.get_quat()))
            origins.append(np.tile(origin,(256,1)))
            directions.append(self.model.directions@rotation.T)
        origins=np.concatenate(origins);directions=np.concatenate(directions)
        distances=np.full(len(origins),np.inf);normals=np.zeros_like(origins)
        geom_ids=np.full(len(origins),-1,dtype=int)
        points=np.full_like(origins,np.nan)
        if mesh is not None:
            # First surface only: opaque geometry naturally hides farther surfaces.
            locations,ray_ids,face_ids=mesh.ray.intersects_location(origins,directions,multiple_hits=False)
            distances[ray_ids]=np.linalg.norm(locations-origins[ray_ids],axis=1)
            normals[ray_ids]=mesh.face_normals[face_ids]
            points[ray_ids]=locations;geom_ids[ray_ids]=owners[face_ids]
        cosines=np.einsum('ij,ij->i',normals,-directions)
        results={}
        for i,(name,_) in enumerate(self.sensors):
            sl=slice(i*256,(i+1)*256)
            result=self.model.response(distances[sl],cosines[sl])
            contributions=result.pop('contributions')
            if diagnostics:
                result.update(distances_m=distances[sl],points_world_m=points[sl],normals_world=normals[sl],
                    directions_world=directions[sl],origin_world_m=origins[i*256],
                    incidence_cosines=cosines[sl],hit_geom_ids=geom_ids[sl],contributions=contributions)
            results[name]=result
        return results
