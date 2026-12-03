import json, sys
psi = {'leg1': 90, 'leg2': 135, 'leg3': 165, 'leg4': 195, 'leg5': 225,
       'leg6': 15, 'leg7': 45, 'leg8': 270, 'leg9': 315}
# platform attachment angles of the 5PSS-S-4PSS prototype (geometry.yaml)
phi = {'leg1': 111.8, 'leg2': 135.1, 'leg3': 158.1, 'leg4': 181.2, 'leg5': 204.6,
       'leg6': 353.5, 'leg7': 24.6, 'leg8': 291.8, 'leg9': 322.8}
def build(R_s=105, c=28, l=125, r_p=55, home_z=141, tab_drop=8, side=None, e=None, branch=1):
    legs = []
    for k, name in enumerate(psi):
        legs.append(dict(name=name, platform=1 if k < 5 else 2, psi_deg=psi[name], phi_deg=phi[name],
                         e=0.0 if e is None else e[name], side=1 if side is None else side[name], branch=branch))
    return dict(R_s=R_s, h_s=35.2, c=c, l=l, r_p=r_p, tab_drop=tab_drop, home_z=home_z,
                crank_range_deg=70, m_platforms=0.15, payload=0.2, grasp_moment_Nmm=150.0,
                side_force=2.0, legs=legs)
if __name__ == '__main__':
    json.dump(build(), open('geometry_pcb.json', 'w'), indent=1)
