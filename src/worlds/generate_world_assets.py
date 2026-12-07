#!/usr/bin/env python3
"""
80x80 m Operasyon Alanli (220x220 m Toplam Dunya) Ultra-Gercekci Afet + Kirsal Arama-Kurtarma
Simulasyonu Varlik Ureticisi:
  1. animated_humans (walk_casualty.dae & walk_blue_worker.dae iskelet animasyonlu yuruyen insanlar)
  2. disaster_terrain (220x220 m 3B engebeli arazi + kentsel cadde agi + kivrimli dere yatagi + PBR dokular)
  3. wooden_bridge (Dere uzerinde 3B ahsap/tas kirsal kopru)
  4. rural_cabin_ruin (Kirsal yikik tas/ahsap dag kulubesi kalintisi)
  5. bush_cluster (Yuksek FPS dostu 3B dogal calilik kumeleri)
  6. command_tent (AFAD / Kurtarma Komuta Ussu cadiri)
  7. rubble_cluster & rural_stone_ruin (3B enkaz ve tas bahce duvari)
  8. Gazebo Harmonic ogre2 PBR uyumlu sehir modelleri (collapsed_police_station_pbr, rescue_fire_truck,
     civilian_hatchback, street_dumpster)
"""
import glob
import os
import re
import shutil
import cv2
import numpy as np

MODELS_DIR = "/home/muhammet/swarm_ws/src/models"
FUEL_BASE = os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org")


def value_noise_2d(shape, res, rng):
    grid = rng.uniform(0.0, 1.0, (res + 1, res + 1)).astype(np.float32)
    h, w = shape
    y = np.linspace(0, res, h, dtype=np.float32)
    x = np.linspace(0, res, w, dtype=np.float32)
    yi = np.floor(y).astype(np.int32)
    xi = np.floor(x).astype(np.int32)
    yf = y - yi
    xf = x - xi
    yi = np.clip(yi, 0, res - 1)
    xi = np.clip(xi, 0, res - 1)
    u = yf * yf * (3.0 - 2.0 * yf)
    v = xf * xf * (3.0 - 2.0 * xf)

    g00 = grid[np.ix_(yi, xi)]
    g10 = grid[np.ix_(yi + 1, xi)]
    g01 = grid[np.ix_(yi, xi + 1)]
    g11 = grid[np.ix_(yi + 1, xi + 1)]

    nx0 = g00 * (1.0 - v[None, :]) + g01 * v[None, :]
    nx1 = g10 * (1.0 - v[None, :]) + g11 * v[None, :]
    return nx0 * (1.0 - u[:, None]) + nx1 * u[:, None]


def fbm_noise(shape, octaves=(4, 8, 16, 32, 64, 128), weights=(0.34, 0.25, 0.18, 0.11, 0.07, 0.05), seed=42):
    rng = np.random.default_rng(seed)
    acc = np.zeros(shape, dtype=np.float32)
    for res, w in zip(octaves, weights):
        acc += w * value_noise_2d(shape, res, rng)
    acc = (acc - acc.min()) / max(1e-6, float(acc.max() - acc.min()))
    return acc


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / np.maximum(1e-6, (edge1 - edge0)), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def normal_map_from_height(height_img, strength=2.4):
    gx = cv2.Sobel(height_img.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3) * strength
    gy = cv2.Sobel(height_img.astype(np.float32), cv2.CV_32F, 0, 1, ksize=3) * strength
    nz = np.ones_like(gx)
    norm = np.sqrt(gx * gx + gy * gy + nz * nz)
    nx = (-gx / norm) * 0.5 + 0.5
    ny = (gy / norm) * 0.5 + 0.5
    n_z = (nz / norm) * 0.5 + 0.5
    bgr = np.stack([n_z, ny, nx], axis=-1)
    return np.clip(bgr * 255.0, 0, 255).astype(np.uint8)


def river_center_x(y_val):
    """Kuzeyden guneye kivrimli akan dogal kirsal dere yatagi merkez denklemi (Dogu m)."""
    return 50.5 + 4.2 * np.sin((y_val - 35.5) / 15.0) + 0.05 * (y_val - 35.5)


def write_model_config(mdir, name, desc):
    with open(os.path.join(mdir, "model.config"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
""")


def build_animated_humans():
    """
    Fotogercekci 3B taranmis yuruyen insan modellerinden (FemaleVisitorWalk & NurseFemaleWalk)
    uc ayri animasyonlu karakter uretir:
      - FemaleVisitorWalk.dae  : Bordo sivil kiyafetli yuruyen kazazede (Mavi = %0 -> KAZAZEDE)
      - CasualtyOrangeWalk.dae : Turuncu-mercan sivil kiyafetli yuruyen kazazede (Mavi = %0 -> KAZAZEDE)
      - WorkerBlueWalk.dae     : Parlak mavi AFAD/kurtarma uniformali yuruyen gorevli (Mavi > %11 -> GOREVLI)
    """
    adir = os.path.join(MODELS_DIR, "animated_humans")
    mdir = os.path.join(adir, "meshes")
    os.makedirs(mdir, exist_ok=True)
    write_model_config(adir, "animated_humans", "Fotogercekci Iskelet Animasyonlu Yuruyen Kazazede ve Mavi Gorevliler")

    fv_candidates = glob.glob(os.path.join(FUEL_BASE, "luca", "models", "femalevisitorwalk", "*", "meshes"))
    nf_candidates = glob.glob(os.path.join(FUEL_BASE, "luca", "models", "nursefemalewalk", "*", "meshes"))
    assert fv_candidates and nf_candidates, "FemaleVisitorWalk veya NurseFemaleWalk bulunamadi!"

    for fn in os.listdir(fv_candidates[0]):
        shutil.copy2(os.path.join(fv_candidates[0], fn), os.path.join(mdir, fn))

    nf_dir = nf_candidates[0]
    nf_dae = open(os.path.join(nf_dir, "NurseFemaleWalk.dae"), "r", encoding="utf-8").read()
    nf_img = cv2.imread(os.path.join(nf_dir, "NurseFemale_Diffuse.png"))
    hsv = cv2.cvtColor(nf_img, cv2.COLOR_BGR2HSV)
    uniform_mask = (hsv[:, :, 1] < 45) & (hsv[:, :, 2] > 115)
    v_norm = (nf_img[:, :, 0].astype(np.float32) / 235.0).clip(0.35, 1.08)[:, :, None]

    # 1) Turuncu-Mercan Sivil Kiyafetli Yuruyen Kazazede (Sifir mavi)
    cas_img = nf_img.copy().astype(np.float32)
    cas_tint = np.array([34.0, 126.0, 230.0], dtype=np.float32)[None, None, :] * v_norm
    cas_img[uniform_mask] = np.clip(cas_tint[uniform_mask], 0, 255)
    cv2.imwrite(os.path.join(mdir, "CasualtyOrange_Diffuse.png"), cas_img.astype(np.uint8))
    with open(os.path.join(mdir, "CasualtyOrangeWalk.dae"), "w", encoding="utf-8") as f:
        f.write(nf_dae.replace("NurseFemale_Diffuse.png", "CasualtyOrange_Diffuse.png"))

    # 2) Parlak Mavi Uniformali Yuruyen Arama-Kurtarma Gorevlisi
    wrk_img = nf_img.copy().astype(np.float32)
    wrk_tint = np.array([235.0, 92.0, 18.0], dtype=np.float32)[None, None, :] * v_norm
    wrk_img[uniform_mask] = np.clip(wrk_tint[uniform_mask], 0, 255)
    cv2.imwrite(os.path.join(mdir, "WorkerBlue_Diffuse.png"), wrk_img.astype(np.uint8))
    with open(os.path.join(mdir, "WorkerBlueWalk.dae"), "w", encoding="utf-8") as f:
        f.write(nf_dae.replace("NurseFemale_Diffuse.png", "WorkerBlue_Diffuse.png"))

    with open(os.path.join(adir, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="animated_humans">
    <static>true</static>
    <link name="link"/>
  </model>
</sdf>
""")
    print("[OK] Fotogercekci animated_humans (FemaleVisitorWalk, CasualtyOrangeWalk, WorkerBlueWalk) hazir.")


def build_pbr_urban_wrappers():
    """Fuel modellerindeki eksik .mtl / doku yollarini Gazebo Harmonic ogre2 PBR formatina cevirir."""
    # 1) Collapsed Police Station (Guvenli 5.58 m tavan yuksekligi icin scale 0.68 0.68 0.65)
    cps_src = os.path.dirname(
        glob.glob(os.path.join(FUEL_BASE, "openrobotics/models/collapsed%20police%20station/*/model.sdf"))[0]
    )
    cps_dst = os.path.join(MODELS_DIR, "collapsed_police_station_pbr")
    os.makedirs(os.path.join(cps_dst, "meshes"), exist_ok=True)
    shutil.copy2(os.path.join(cps_src, "meshes", "collapsed_police_station.dae"), os.path.join(cps_dst, "meshes"))
    for tex in glob.glob(os.path.join(cps_src, "materials", "textures", "*")):
        shutil.copy2(tex, os.path.join(cps_dst, "meshes", os.path.basename(tex)))
    write_model_config(cps_dst, "collapsed_police_station_pbr", "Yikilmis Kamu Binasi / Karakol Enkazi (PBR)")
    with open(os.path.join(cps_dst, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="collapsed_police_station_pbr">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <mesh>
            <scale>0.68 0.68 0.65</scale>
            <uri>model://collapsed_police_station_pbr/meshes/collapsed_police_station.dae</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <mesh>
            <scale>0.68 0.68 0.65</scale>
            <uri>model://collapsed_police_station_pbr/meshes/collapsed_police_station.dae</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
""")

    # 2) Rescue Fire Truck (Itfaiye Araci - scale 0.075 -> 2.66m x 9.3m x 2.51m)
    ft_src = os.path.dirname(glob.glob(os.path.join(FUEL_BASE, "openrobotics/models/fire%20truck/*/model.sdf"))[0])
    suv_src = os.path.dirname(glob.glob(os.path.join(FUEL_BASE, "openrobotics/models/suv/*/model.sdf"))[0])
    ft_dst = os.path.join(MODELS_DIR, "rescue_fire_truck")
    os.makedirs(os.path.join(ft_dst, "meshes"), exist_ok=True)
    shutil.copy2(os.path.join(ft_src, "meshes", "fire_truck.obj"), os.path.join(ft_dst, "meshes", "fire_truck.obj"))
    shutil.copy2(os.path.join(ft_src, "materials", "textures", "fire_truck.png"), os.path.join(ft_dst, "meshes", "fire_truck.png"))
    shutil.copy2(os.path.join(suv_src, "materials", "textures", "suv.png"), os.path.join(ft_dst, "meshes", "suv.png"))
    shutil.copy2(os.path.join(suv_src, "materials", "textures", "wheels_01.png"), os.path.join(ft_dst, "meshes", "wheels_01.png"))
    mtl_txt = open(os.path.join(ft_src, "meshes", "fire_truck.mtl")).read()
    mtl_txt = mtl_txt.replace("model://suv/materials/textures/", "")
    mtl_txt = re.sub(r"^\s*Tr\s+.*$", "", mtl_txt, flags=re.M)
    with open(os.path.join(ft_dst, "meshes", "fire_truck.mtl"), "w") as f:
        f.write(mtl_txt)
    write_model_config(ft_dst, "rescue_fire_truck", "Arama-Kurtarma Itfaiye Araci")
    with open(os.path.join(ft_dst, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="rescue_fire_truck">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <mesh>
            <scale>0.075 0.075 0.075</scale>
            <uri>model://rescue_fire_truck/meshes/fire_truck.obj</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <mesh>
            <scale>0.075 0.075 0.075</scale>
            <uri>model://rescue_fire_truck/meshes/fire_truck.obj</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
""")

    # 3) Civilian Hatchback (Sivil Otomobil - Kirmizi/Bordo degil, dogal gri-gumus veya kendi dokusu; kontrol edelim!)
    hb_src = os.path.dirname(glob.glob(os.path.join(FUEL_BASE, "openrobotics/models/hatchback/*/model.sdf"))[0])
    hb_dst = os.path.join(MODELS_DIR, "civilian_hatchback")
    os.makedirs(os.path.join(hb_dst, "meshes"), exist_ok=True)
    shutil.copy2(os.path.join(hb_src, "meshes", "hatchback.obj"), os.path.join(hb_dst, "meshes", "hatchback.obj"))
    for tex in glob.glob(os.path.join(hb_src, "materials", "textures", "*")):
        shutil.copy2(tex, os.path.join(hb_dst, "meshes", os.path.basename(tex)))
    hb_mtl = open(os.path.join(hb_src, "meshes", "hatchback.mtl")).read()
    hb_mtl = hb_mtl.replace("model://hatchback/materials/textures/", "")
    hb_mtl = re.sub(r"^\s*Tr\s+.*$", "", hb_mtl, flags=re.M)
    with open(os.path.join(hb_dst, "meshes", "hatchback.mtl"), "w") as f:
        f.write(hb_mtl)
    write_model_config(hb_dst, "civilian_hatchback", "Sivil Hatchback Otomobil")
    with open(os.path.join(hb_dst, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="civilian_hatchback">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <mesh>
            <scale>0.0254 0.0254 0.0254</scale>
            <uri>model://civilian_hatchback/meshes/hatchback.obj</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <mesh>
            <scale>0.0254 0.0254 0.0254</scale>
            <uri>model://civilian_hatchback/meshes/hatchback.obj</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
""")

    # 4) Street Dumpster (Sokak Konteyneri - PBR yipranmis metal dokulu)
    dp_src = os.path.dirname(glob.glob(os.path.join(FUEL_BASE, "openrobotics/models/dumpster/*/model.sdf"))[0])
    dp_dst = os.path.join(MODELS_DIR, "street_dumpster")
    os.makedirs(os.path.join(dp_dst, "meshes"), exist_ok=True)
    os.makedirs(os.path.join(dp_dst, "materials", "textures"), exist_ok=True)
    shutil.copy2(os.path.join(dp_src, "meshes", "dumpster.dae"), os.path.join(dp_dst, "meshes", "dumpster.dae"))
    n_dp = fbm_noise((256, 256), (8, 16, 32, 64), (0.35, 0.30, 0.20, 0.15), seed=812)
    dp_img = np.clip(
        np.array([62, 86, 66], dtype=np.float32)[None, None, :] + (n_dp[:, :, None] - 0.5) * 34.0,
        0, 255
    ).astype(np.uint8)
    cv2.imwrite(os.path.join(dp_dst, "materials", "textures", "dumpster_albedo.png"), dp_img)
    write_model_config(dp_dst, "street_dumpster", "Sokak Atik Konteyneri (Static PBR)")
    with open(os.path.join(dp_dst, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="street_dumpster">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <mesh>
            <scale>0.9 0.9 0.9</scale>
            <uri>model://street_dumpster/meshes/dumpster.dae</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <scale>0.9 0.9 0.9</scale>
            <uri>model://street_dumpster/meshes/dumpster.dae</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <pbr>
            <metal>
              <albedo_map>model://street_dumpster/materials/textures/dumpster_albedo.png</albedo_map>
              <roughness>0.65</roughness>
              <metalness>0.35</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""")
    print("[OK] PBR sehir modelleri (police_station, fire_truck, hatchback, dumpster) hazir.")


def build_bridge_cabin_tent_bush_rubble():
    """Ahsap/Tas Dere Koprusu, Yikik Dag Kulubesi, AFAD Komuta Cadiri, Calilik, Moloz ve Tas Duvar."""
    rng = np.random.default_rng(707)

    # Ortak ahsap PBR dokusu
    wood_n = fbm_noise((512, 512), (4, 12, 32, 96), (0.35, 0.30, 0.20, 0.15), seed=610)
    plank_stripes = (np.sin(np.linspace(0, 14 * np.pi, 512)[:, None]) * 0.5 + 0.5)
    wood_bgr = np.clip(
        np.array([62, 92, 124], dtype=np.float32)[None, None, :]
        + (wood_n[:, :, None] - 0.5) * 34.0
        + (plank_stripes[:, :, None] - 0.5) * 14.0,
        0, 255
    ).astype(np.uint8)
    # Tahta derz cizgileri
    for py in range(0, 512, 64):
        cv2.line(wood_bgr, (0, py), (512, py), (38, 54, 74), 2)

    # Ortak kirsal tas dokusu
    n_st = fbm_noise((512, 512), (10, 20, 40, 80), (0.35, 0.30, 0.20, 0.15), seed=777)
    stone_u8 = np.clip(
        np.array([104, 110, 114], dtype=np.float32)[None, None, :]
        + (n_st[:, :, None] - 0.5) * 52.0
        + rng.normal(0, 6.0, (512, 512, 3)).astype(np.float32),
        0, 255
    ).astype(np.uint8)
    stone_norm = normal_map_from_height(cv2.cvtColor(stone_u8, cv2.COLOR_BGR2GRAY) / 255.0, strength=3.2)

    # --- 1) WOODEN BRIDGE (Dere Uzeri 3B Ahsap/Tas Kopru: 8.2m uzunluk, 3.6m genislik) ---
    bdir = os.path.join(MODELS_DIR, "wooden_bridge")
    os.makedirs(os.path.join(bdir, "materials", "textures"), exist_ok=True)
    cv2.imwrite(os.path.join(bdir, "materials", "textures", "wood_albedo.png"), wood_bgr)
    cv2.imwrite(
        os.path.join(bdir, "materials", "textures", "wood_normal.png"),
        normal_map_from_height(cv2.cvtColor(wood_bgr, cv2.COLOR_BGR2GRAY) / 255.0, strength=2.6)
    )
    cv2.imwrite(os.path.join(bdir, "materials", "textures", "stone_albedo.png"), stone_u8)
    write_model_config(bdir, "wooden_bridge", "Dere Yatagi Uzerinde 3B Ahsap ve Tas Kirsal Kopru")

    bridge_parts = [
        # Tas kenar ayaklari (abutments)
        ("abutment_west", "-3.4 0 0.18 0 0 0", "1.4 3.8 0.56", "stone_albedo.png"),
        ("abutment_east", "3.4 0 0.18 0 0 0", "1.4 3.8 0.56", "stone_albedo.png"),
        # Egimli giris rampalari + ana ahsap tabliye
        ("ramp_west", "-3.3 0 0.32 0 -0.14 0", "1.8 3.4 0.14", "wood_albedo.png"),
        ("ramp_east", "3.3 0 0.32 0 0.14 0", "1.8 3.4 0.14", "wood_albedo.png"),
        ("deck_main", "0 0 0.44 0 0 0", "5.2 3.4 0.16", "wood_albedo.png"),
        # Yan korkuluk babalari ve trabzanlar
        ("rail_north_top", "0 1.62 1.15 0 0 0", "6.2 0.12 0.10", "wood_albedo.png"),
        ("rail_north_mid", "0 1.62 0.82 0 0 0", "6.2 0.10 0.08", "wood_albedo.png"),
        ("rail_south_top", "0 -1.62 1.15 0 0 0", "6.2 0.12 0.10", "wood_albedo.png"),
        ("rail_south_mid", "0 -1.62 0.82 0 0 0", "6.2 0.10 0.08", "wood_albedo.png"),
    ]
    for idx, px in enumerate([-2.8, -1.4, 0.0, 1.4, 2.8]):
        bridge_parts.append((f"post_n_{idx}", f"{px} 1.62 0.80 0 0 0", "0.14 0.14 0.82", "wood_albedo.png"))
        bridge_parts.append((f"post_s_{idx}", f"{px} -1.62 0.80 0 0 0", "0.14 0.14 0.82", "wood_albedo.png"))

    b_xml = []
    for pname, ppose, psize, ptex in bridge_parts:
        b_xml.append(f"""
      <collision name="{pname}_c"><pose>{ppose}</pose><geometry><box><size>{psize}</size></box></geometry></collision>
      <visual name="{pname}_v">
        <pose>{ppose}</pose>
        <geometry><box><size>{psize}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://wooden_bridge/materials/textures/{ptex}</albedo_map>
            <roughness>0.88</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(bdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="wooden_bridge">
    <static>true</static>
    <link name="link">{''.join(b_xml)}
    </link>
  </model>
</sdf>
""")

    # --- 2) RURAL CABIN RUIN (Kirsal Yikik Tas/Ahsap Dag Kulubesi Kalintisi - Maks Z = 2.65 m) ---
    cdir = os.path.join(MODELS_DIR, "rural_cabin_ruin")
    os.makedirs(os.path.join(cdir, "materials", "textures"), exist_ok=True)
    cv2.imwrite(os.path.join(cdir, "materials", "textures", "stone_albedo.png"), stone_u8)
    cv2.imwrite(os.path.join(cdir, "materials", "textures", "wood_albedo.png"), wood_bgr)
    write_model_config(cdir, "rural_cabin_ruin", "Yari Yikilmis Tas ve Ahsap Kirsal Dag Kulubesi")
    cabin_parts = [
        ("wall_back", "0 1.8 1.05 0 0 0", "5.0 0.38 2.10", "stone_albedo.png"),
        ("wall_west", "-2.3 0 0.95 0 0 0", "0.38 3.9 1.90", "stone_albedo.png"),
        ("wall_east_broken", "2.3 0.5 0.62 0 0 0", "0.38 2.8 1.24", "stone_albedo.png"),
        ("wall_front_left", "-1.4 -1.8 0.78 0 0 0", "2.1 0.38 1.56", "stone_albedo.png"),
        ("roof_half_intact", "-0.9 0.3 2.15 0.32 0.08 0", "2.8 4.1 0.14", "wood_albedo.png"),
        ("roof_collapsed_slab", "1.1 -0.2 0.85 -0.45 0.35 0.18", "2.4 3.2 0.14", "wood_albedo.png"),
        ("beam_1", "0.2 0.8 1.45 0.0 0.42 0.1", "3.6 0.20 0.20", "wood_albedo.png"),
    ]
    c_xml = []
    for pname, ppose, psize, ptex in cabin_parts:
        c_xml.append(f"""
      <collision name="{pname}_c"><pose>{ppose}</pose><geometry><box><size>{psize}</size></box></geometry></collision>
      <visual name="{pname}_v">
        <pose>{ppose}</pose>
        <geometry><box><size>{psize}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://rural_cabin_ruin/materials/textures/{ptex}</albedo_map>
            <roughness>0.92</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(cdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="rural_cabin_ruin">
    <static>true</static>
    <link name="link">{''.join(c_xml)}
    </link>
  </model>
</sdf>
""")

    # --- 3) COMMAND TENT (AFAD / Kurtarma Komuta Ussu Cadiri - 5.4x3.8x2.6 m, Notr Keten/Haki) ---
    tdir = os.path.join(MODELS_DIR, "command_tent")
    os.makedirs(os.path.join(tdir, "materials", "textures"), exist_ok=True)
    n_cv = fbm_noise((256, 256), (8, 16, 32), (0.5, 0.3, 0.2), seed=411)
    canvas_img = np.clip(
        np.array([178, 188, 186], dtype=np.float32)[None, None, :] + (n_cv[:, :, None] - 0.5) * 18.0,
        0, 255
    ).astype(np.uint8)
    # Kirmizi hilal/serit yerine dusuk doygunluklu koyu haki serit (YOLO/HSV sifir yanlis alarm!)
    cv2.rectangle(canvas_img, (0, 110), (256, 146), (82, 98, 86), -1)
    cv2.imwrite(os.path.join(tdir, "materials", "textures", "tent_canvas.png"), canvas_img)
    write_model_config(tdir, "command_tent", "Arama-Kurtarma Saha Komuta Cadiri")
    tent_parts = [
        ("tent_body", "0 0 0.90 0 0 0", "5.2 3.6 1.80"),
        ("roof_slope_n", "0 0.92 2.12 -0.46 0 0", "5.4 2.15 0.12"),
        ("roof_slope_s", "0 -0.92 2.12 0.46 0 0", "5.4 2.15 0.12"),
        ("awning_front", "2.95 0 1.72 0 0.15 0", "1.1 3.4 0.08"),
    ]
    t_xml = []
    for pname, ppose, psize in tent_parts:
        t_xml.append(f"""
      <collision name="{pname}_c"><pose>{ppose}</pose><geometry><box><size>{psize}</size></box></geometry></collision>
      <visual name="{pname}_v">
        <pose>{ppose}</pose>
        <geometry><box><size>{psize}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://command_tent/materials/textures/tent_canvas.png</albedo_map>
            <roughness>0.85</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(tdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="command_tent">
    <static>true</static>
    <link name="link">{''.join(t_xml)}
    </link>
  </model>
</sdf>
""")

    # --- 4) BUSH CLUSTER (Dogal 3B Calilik Kumesi - cast_shadows=false ile yuksek FPS!) ---
    shdir = os.path.join(MODELS_DIR, "bush_cluster")
    os.makedirs(os.path.join(shdir, "materials", "textures"), exist_ok=True)
    n_lf = fbm_noise((256, 256), (12, 24, 48, 96), (0.25, 0.30, 0.25, 0.20), seed=920)
    leaf_img = np.clip(
        np.array([42, 86, 56], dtype=np.float32)[None, None, :]
        + (n_lf[:, :, None] - 0.5) * np.array([22, 42, 30], dtype=np.float32),
        0, 255
    ).astype(np.uint8)
    cv2.imwrite(os.path.join(shdir, "materials", "textures", "bush_albedo.png"), leaf_img)
    write_model_config(shdir, "bush_cluster", "Kirsal Dogal Calilik Kumesi")
    spheres = [
        ("main", "0 0 0.48 0 0 0", "0.72"),
        ("side_1", "0.55 0.30 0.38 0 0 0", "0.54"),
        ("side_2", "-0.50 0.25 0.35 0 0 0", "0.50"),
        ("side_3", "0.15 -0.48 0.34 0 0 0", "0.48"),
    ]
    sh_xml = []
    for sname, spose, srad in spheres:
        sh_xml.append(f"""
      <visual name="{sname}_v">
        <cast_shadows>false</cast_shadows>
        <pose>{spose}</pose>
        <geometry><ellipsoid><radii>{srad} {float(srad)*0.92:.2f} {float(srad)*0.72:.2f}</radii></ellipsoid></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://bush_cluster/materials/textures/bush_albedo.png</albedo_map>
            <roughness>0.94</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(shdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="bush_cluster">
    <static>true</static>
    <link name="link">
      <collision name="col"><pose>0 0 0.42 0 0 0</pose><geometry><sphere><radius>0.75</radius></sphere></geometry></collision>{''.join(sh_xml)}
    </link>
  </model>
</sdf>
""")

    # --- 5) RUBBLE CLUSTER & RURAL STONE RUIN (cast_shadows=false optimizasyonlu) ---
    rdir = os.path.join(MODELS_DIR, "rubble_cluster")
    os.makedirs(os.path.join(rdir, "materials", "textures"), exist_ok=True)
    n_det = fbm_noise((512, 512), (8, 16, 32, 64, 128), (0.30, 0.25, 0.20, 0.15, 0.10), seed=555)
    conc = (
        np.array([124, 128, 134], dtype=np.float32)[None, None, :]
        + (n_det[:, :, None] - 0.5) * 48.0
        + rng.normal(0, 7.0, (512, 512, 3)).astype(np.float32)
    )
    brick_mask = smoothstep(0.55, 0.72, fbm_noise((512, 512), (6, 14, 28), (0.5, 0.3, 0.2), seed=557))
    brick_col = np.array([76, 92, 138], dtype=np.float32)[None, None, :]
    conc_u8 = np.clip(conc * (1.0 - 0.45 * brick_mask[:, :, None]) + brick_col * (0.45 * brick_mask[:, :, None]), 0, 255).astype(np.uint8)
    cv2.imwrite(os.path.join(rdir, "materials", "textures", "rubble_albedo.png"), conc_u8)
    cv2.imwrite(
        os.path.join(rdir, "materials", "textures", "rubble_normal.png"),
        normal_map_from_height(cv2.cvtColor(conc_u8, cv2.COLOR_BGR2GRAY) / 255.0, strength=3.0),
    )
    write_model_config(rdir, "rubble_cluster", "3B Deprem Beton Enkaz ve Yikik Duvar Bloklari Kumesi")
    blocks = [
        ("base_mound", "0 0 0.22 0.05 -0.04 0.2", "3.4 2.6 0.44"),
        ("slab_1", "-0.55 0.25 0.58 0.28 -0.22 0.45", "1.9 1.3 0.24"),
        ("slab_2", "0.75 -0.30 0.52 -0.32 0.18 -0.60", "1.7 1.1 0.22"),
        ("wall_chunk", "0.10 0.45 0.92 0.18 0.34 0.15", "1.5 0.32 1.15"),
        ("pillar_fallen", "-0.35 -0.55 0.48 0.08 0.24 0.85", "2.3 0.36 0.36"),
        ("block_top", "0.35 0.05 0.78 -0.25 -0.30 1.10", "0.95 0.75 0.42"),
    ]
    r_xml = []
    for bname, bpose, bsize in blocks:
        r_xml.append(f"""
      <collision name="{bname}_col"><pose>{bpose}</pose><geometry><box><size>{bsize}</size></box></geometry></collision>
      <visual name="{bname}_vis">
        <cast_shadows>false</cast_shadows>
        <pose>{bpose}</pose>
        <geometry><box><size>{bsize}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://rubble_cluster/materials/textures/rubble_albedo.png</albedo_map>
            <normal_map>model://rubble_cluster/materials/textures/rubble_normal.png</normal_map>
            <roughness>0.92</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(rdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9"><model name="rubble_cluster"><static>true</static><link name="link">{''.join(r_xml)}</link></model></sdf>
""")

    sdir = os.path.join(MODELS_DIR, "rural_stone_ruin")
    os.makedirs(os.path.join(sdir, "materials", "textures"), exist_ok=True)
    cv2.imwrite(os.path.join(sdir, "materials", "textures", "stone_albedo.png"), stone_u8)
    cv2.imwrite(os.path.join(sdir, "materials", "textures", "stone_normal.png"), stone_norm)
    write_model_config(sdir, "rural_stone_ruin", "Kirsal Yikik Tas Bahce Duvari Kalintisi")
    sblocks = [
        ("wall_main", "0 0 0.42 0 0 0", "3.8 0.45 0.84"),
        ("wall_corner", "1.75 0.95 0.34 0 0.08 1.5708", "2.1 0.42 0.68"),
        ("fallen_stones_1", "-1.3 -0.45 0.18 0.25 -0.15 0.4", "1.1 0.65 0.36"),
        ("fallen_stones_2", "0.6 0.42 0.16 -0.2 0.22 -0.5", "0.85 0.55 0.32"),
    ]
    s_xml = []
    for bname, bpose, bsize in sblocks:
        s_xml.append(f"""
      <collision name="{bname}_col"><pose>{bpose}</pose><geometry><box><size>{bsize}</size></box></geometry></collision>
      <visual name="{bname}_vis">
        <cast_shadows>false</cast_shadows>
        <pose>{bpose}</pose>
        <geometry><box><size>{bsize}</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal>
            <albedo_map>model://rural_stone_ruin/materials/textures/stone_albedo.png</albedo_map>
            <normal_map>model://rural_stone_ruin/materials/textures/stone_normal.png</normal_map>
            <roughness>0.95</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>""")
    with open(os.path.join(sdir, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<sdf version="1.9"><model name="rural_stone_ruin"><static>true</static><link name="link">{''.join(s_xml)}</link></model></sdf>
""")
    print("[OK] wooden_bridge, rural_cabin_ruin, command_tent, bush_cluster, rubble_cluster hazir.")


def build_expanded_disaster_terrain():
    """
    220 x 220 m (Dogu: [-45..+175 m], Kuzey: [-45..+175 m]) 3B Engebeli PBR Arazi:
      - 80 x 80 m Gorev Sahasi (Dogu 0..80, Kuzey 0..80)
      - Bati (Dogu 0..38 m): Sehir cadde agi, kavsaklar, deprem catlaklari, yikik bina tabanlari
      - Dogu (Dogu 38..80+ m): Kivrimli dogal dere yatagi (parlak su yansimali), dere kiyisi cakillari,
        kopru uzerinden gecen toprak patika, cayir/orman dokusu ve 3B tepeler!
    """
    tdir = os.path.join(MODELS_DIR, "disaster_terrain")
    os.makedirs(os.path.join(tdir, "meshes"), exist_ok=True)
    os.makedirs(os.path.join(tdir, "materials", "textures"), exist_ok=True)

    x_min, x_max = -45.0, 175.0
    y_min, y_max = -45.0, 175.0
    span_x = x_max - x_min  # 220 m
    span_y = y_max - y_min  # 220 m

    tex_n = 2048
    xs = np.linspace(x_min, x_max, tex_n, dtype=np.float32)[None, :]
    ys = np.linspace(y_max, y_min, tex_n, dtype=np.float32)[:, None]

    n_macro = fbm_noise((tex_n, tex_n), (3, 6, 12, 24), (0.45, 0.30, 0.15, 0.10), seed=101)
    n_detail = fbm_noise((tex_n, tex_n), (16, 32, 64, 128, 256), (0.30, 0.25, 0.20, 0.15, 0.10), seed=202)
    rng_fine = np.random.default_rng(303)
    n_grain = rng_fine.normal(0.0, 1.0, (tex_n, tex_n)).astype(np.float32)

    urban_dirt = (
        np.array([96, 112, 126], dtype=np.float32)[None, None, :]
        + (n_macro[:, :, None] - 0.5) * np.array([22, 25, 28], dtype=np.float32)
        + (n_detail[:, :, None] - 0.5) * np.array([18, 20, 22], dtype=np.float32)
        + n_grain[:, :, None] * 4.5
    )
    rubble_dust = (
        np.array([108, 114, 124], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * np.array([28, 28, 30], dtype=np.float32)
        + n_grain[:, :, None] * 6.0
    )
    lush_grass = (
        np.array([52, 96, 70], dtype=np.float32)[None, None, :]
        + (n_macro[:, :, None] - 0.5) * np.array([14, 28, 22], dtype=np.float32)
        + (n_detail[:, :, None] - 0.5) * np.array([12, 22, 16], dtype=np.float32)
        + n_grain[:, :, None] * 4.0
    )
    dry_meadow = (
        np.array([68, 112, 104], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * np.array([14, 20, 22], dtype=np.float32)
        + n_grain[:, :, None] * 4.0
    )
    rural_ground = lush_grass * (1.0 - 0.40 * n_macro[:, :, None]) + dry_meadow * (0.40 * n_macro[:, :, None])

    # Dogal Kasaba -> Kirsal gecis (Dogu ~ 37.5 m etrafinda organik gecis)
    transition_x = 37.5 + 4.8 * (n_macro - 0.5) * 2.0 + 2.2 * np.sin(ys / 14.0)
    rural_mask = smoothstep(transition_x - 6.0, transition_x + 6.0, xs)
    canvas = urban_dirt * (1.0 - rural_mask[:, :, None]) + rural_ground * rural_mask[:, :, None]

    # Yikilmis binalarin altina beton/moloz tozu tabani
    rubble_zones = [
        (-2.0, 21.5, 9.5, 7.5), (7.5, 55.0, 9.5, 9.0), (26.0, 72.0, 9.5, 7.5),
        (-18.0, 44.0, 10.0, 8.5), (23.5, 13.0, 4.2, 3.5), (27.5, 43.0, 4.2, 3.5),
    ]
    for rx, ry, sx, sy in rubble_zones:
        d = np.sqrt(((xs - rx) / sx) ** 2 + ((ys - ry) / sy) ** 2)
        m = 1.0 - smoothstep(0.65, 1.20, d + 0.22 * (n_detail - 0.5))
        canvas = canvas * (1.0 - 0.82 * m[:, :, None]) + rubble_dust * (0.82 * m[:, :, None])

    # --- SEHIR CADDE AGI (Ana Kuzey-Guney Bulvari + Bati Sokagi + 2 Dogu-Bati Ara Caddesi) ---
    asphalt = (
        np.array([60, 62, 64], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * 14.0
        + n_grain[:, :, None] * 4.5
    )
    # 1. Ana Cadde: Dogu = 16.5 m, Kuzey = -38..+115 m
    rm_main = (1.0 - smoothstep(2.9, 3.6, np.abs(xs - 16.5) + 0.22 * (n_detail - 0.5))) * smoothstep(-40.0, -33.0, ys) * (1.0 - smoothstep(110.0, 120.0, ys))
    # 2. Bati Arka Sokak: Dogu = -11.0 m, Kuzey = -30..+95 m
    rm_west = (1.0 - smoothstep(2.2, 2.8, np.abs(xs + 11.0) + 0.2 * (n_detail - 0.5))) * smoothstep(-32.0, -25.0, ys) * (1.0 - smoothstep(92.0, 100.0, ys))
    # 3. Kuzey Ara Cadde: Kuzey = 60.5 m, Dogu = -30..+34 m
    rm_north_ew = (1.0 - smoothstep(2.1, 2.7, np.abs(ys - 60.5) + 0.2 * (n_detail - 0.5))) * smoothstep(-32.0, -25.0, xs) * (1.0 - smoothstep(31.0, 37.0, xs))

    road_total = np.clip(rm_main + rm_west + rm_north_ew, 0.0, 1.0)
    canvas = canvas * (1.0 - road_total[:, :, None]) + asphalt * road_total[:, :, None]

    # --- ARA CADDE -> KOPRU -> KIRSAL ORMAN PATIKASI (Kuzey ~ 34..36 m) ---
    # Kopru merkezi: (Dogu = 50.5, Kuzey = 35.5)
    trail_y = np.where(
        xs < 34.0,
        35.5,
        np.where(
            xs < 56.0,
            35.5,
            35.5 + 6.5 * np.sin((xs - 56.0) / 13.0) + 0.16 * (xs - 56.0)
        )
    )
    trail_hw = np.where(xs < 34.0, 2.3, 1.45)
    t_dist = np.abs(ys - trail_y) + 0.25 * (n_detail - 0.5)
    t_mask = (1.0 - smoothstep(trail_hw - 0.3, trail_hw + 0.5, t_dist)) * smoothstep(-30.0, -24.0, xs) * (1.0 - smoothstep(118.0, 128.0, xs))
    dirt_track = (
        np.array([86, 106, 124], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * 18.0
        + n_grain[:, :, None] * 4.0
    )
    ew_blend = smoothstep(29.0, 38.0, xs)[:, :, None]
    ew_surf = asphalt * (1.0 - ew_blend) + dirt_track * ew_blend
    canvas = canvas * (1.0 - 0.90 * t_mask[:, :, None]) + ew_surf * (0.90 * t_mask[:, :, None])
    road_total = np.clip(road_total + t_mask * (1.0 - smoothstep(29.0, 38.0, xs)), 0.0, 1.0)

    # Asfalt serit cizgileri ve toz birikintileri
    faded_white = np.array([172, 176, 178], dtype=np.float32)[None, None, :]
    stripe_m = ((np.abs(xs - 16.5) < 0.10) & (np.mod(ys + 40.0, 5.5) < 2.6) & (ys > -30.0) & (ys < 105.0)).astype(np.float32) * (n_detail > 0.32).astype(np.float32) * rm_main
    canvas = canvas * (1.0 - 0.65 * stripe_m[:, :, None]) + faded_white * (0.65 * stripe_m[:, :, None])
    dust_patch = smoothstep(0.56, 0.78, n_detail) * road_total
    canvas = canvas * (1.0 - 0.36 * dust_patch[:, :, None]) + rubble_dust * (0.36 * dust_patch[:, :, None])

    # --- DOGAL KIVRIMLI DERE / SU YATAGI (Kuzey -45..+175 m boyunca akan dere!) ---
    # Not: Suyun rengi dogal koyu zeytin-turkuaz/arduvaz dere suyu (BGR: [92, 88, 56] -> OpenCV HSV H~93, S~98 ama YOLO person degil
    # VE uzerinde insan yurumuyor; yine de H=86..90 turkuaz-yesil nehir tonu secerek Mavi Uniforma H=[95..135] bandina HIC girmemesini sagliyoruz!)
    rc_x = river_center_x(ys)
    r_dist = np.abs(xs - rc_x) + 0.42 * (n_detail - 0.5)
    bank_mask = 1.0 - smoothstep(2.4, 4.1, r_dist)
    water_mask = 1.0 - smoothstep(1.45, 2.15, r_dist)

    pebble_bank = (
        np.array([98, 108, 116], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * 32.0
        + n_grain[:, :, None] * 6.5
    )
    # Dogal dag deresi rengi (Yesil-arduvaz nehir suyu, H ~ 84 -> mavi uniforma filtre bandinin disinda ve cok gercekci!)
    deep_water = (
        np.array([86, 92, 54], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * np.array([14, 16, 10], dtype=np.float32)
    )
    shallow_ripple = (
        np.array([116, 124, 88], dtype=np.float32)[None, None, :]
        + n_grain[:, :, None] * 4.0
    )
    ripple_w = smoothstep(0.58, 0.82, fbm_noise((tex_n, tex_n), (24, 64, 160), (0.4, 0.35, 0.25), seed=991))
    river_water = deep_water * (1.0 - 0.35 * ripple_w[:, :, None]) + shallow_ripple * (0.35 * ripple_w[:, :, None])

    canvas = canvas * (1.0 - 0.88 * bank_mask[:, :, None]) + pebble_bank * (0.88 * bank_mask[:, :, None])
    canvas = canvas * (1.0 - 0.96 * water_mask[:, :, None]) + river_water * (0.96 * water_mask[:, :, None])

    # --- KOMUTA USSU BETON APRON VE KALKIS PISTLERI (0,0) & (40,0) ---
    concrete_pad = (
        np.array([118, 120, 122], dtype=np.float32)[None, None, :]
        + (n_detail[:, :, None] - 0.5) * 10.0
        + n_grain[:, :, None] * 3.0
    )
    apron_m = 1.0 - smoothstep(6.2, 7.5, np.maximum(np.abs(xs + 2.5), np.abs(ys + 1.5)))
    canvas = canvas * (1.0 - 0.86 * apron_m[:, :, None]) + concrete_pad * (0.86 * apron_m[:, :, None])

    img_bgr = np.clip(canvas, 0, 255).astype(np.uint8)

    def world_to_px(wx, wy):
        px = int(round((wx - x_min) / span_x * (tex_n - 1)))
        py = int(round((y_max - wy) / span_y * (tex_n - 1)))
        return px, py

    # Gercekci deprem asfalt yariklari
    rng_cr = np.random.default_rng(909)
    for cy in [10.5, 25.0, 43.0, 56.5, 72.0]:
        pts = []
        cur_y = cy
        for wx_pt in np.linspace(13.5, 19.5, 14):
            cur_y += float(rng_cr.uniform(-0.30, 0.30))
            pts.append(world_to_px(float(wx_pt), cur_y))
        cv2.polylines(img_bgr, [np.array(pts, dtype=np.int32).reshape((-1, 1, 2))], False, (34, 35, 36), 2, cv2.LINE_AA)

    # Helipad H1 (0, 0) ve H2 (40, 0 - 80x80 saha Sektor 2 girisi!)
    for hx, hy in [(0.0, 0.0), (40.0, 0.0)]:
        cx, cy = world_to_px(hx, hy)
        rad = int(round(1.85 / span_x * tex_n))
        cv2.circle(img_bgr, (cx, cy), rad, (74, 76, 78), -1, lineType=cv2.LINE_AA)
        cv2.circle(img_bgr, (cx, cy), rad, (195, 198, 200), 3, lineType=cv2.LINE_AA)
        hw = int(rad * 0.36); hh = int(rad * 0.46); th = max(2, int(rad * 0.14))
        cv2.line(img_bgr, (cx - hw, cy - hh), (cx - hw, cy + hh), (210, 212, 214), th, cv2.LINE_AA)
        cv2.line(img_bgr, (cx + hw, cy - hh), (cx + hw, cy + hh), (210, 212, 214), th, cv2.LINE_AA)
        cv2.line(img_bgr, (cx - hw, cy), (cx + hw, cy), (210, 212, 214), th, cv2.LINE_AA)

    # 80x80 m Operasyon Sahasi Ince Kesikli Sinir Cizgisi (Notr koyu gri, S=0)
    for s in range(0, 80, 5):
        for q1, q2 in [
            (world_to_px(s, 0.0), world_to_px(s + 2.5, 0.0)),
            (world_to_px(s, 80.0), world_to_px(s + 2.5, 80.0)),
            (world_to_px(0.0, s), world_to_px(0.0, s + 2.5)),
            (world_to_px(80.0, s), world_to_px(80.0, s + 2.5)),
        ]:
            cv2.line(img_bgr, q1, q2, (82, 84, 86), 2, cv2.LINE_AA)

    cv2.imwrite(os.path.join(tdir, "materials", "textures", "terrain_albedo.png"), img_bgr)
    gray_h = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
    cv2.imwrite(os.path.join(tdir, "materials", "textures", "terrain_normal.png"), normal_map_from_height(gray_h, strength=2.1))

    # Roughness haritasi: Dere suyu parlak yansimali (0.16), asfalt orta (0.78), cimen/toprak mat (0.94)!
    rough_f = 0.94 - 0.15 * road_total - 0.76 * water_mask
    rough_u8 = np.clip(rough_f * 255.0, 35, 250).astype(np.uint8)
    cv2.imwrite(
        os.path.join(tdir, "materials", "textures", "terrain_roughness.png"),
        cv2.resize(rough_u8, (1024, 1024), interpolation=cv2.INTER_AREA),
    )

    # --- 3B ENGEBELI ARAZI MESH'I (220x220 m, 1.5 m izgarayla yuksek FPS + dogal tepeler ve dere yatagi!) ---
    nx_verts = 148
    ny_verts = 148
    gx = np.linspace(x_min, x_max, nx_verts)
    gy = np.linspace(y_min, y_max, ny_verts)
    XX, YY = np.meshgrid(gx, gy)
    ZZ = np.zeros_like(XX, dtype=np.float64)

    # Saha ici yumusak kirsal tepecikler + Saha disi ufuk daglari/tepeleri
    hills = [
        # Saha ici kirsal tepecikler (Insanlardan ve dereden uzak dogal engebe)
        (64.0, 22.0, 7.5, 0.55),
        (73.0, 44.0, 7.0, 0.62),
        (60.0, 73.0, 6.5, 0.48),
        (43.0, 62.0, 5.5, 0.35),
        (72.0, 10.0, 6.5, 0.50),
        # Dis cevre ufuk tepeleri (220x220m sinirlarinda gercek vadi/kasaba hissi!)
        (108.0, 20.0, 22.0, 3.60),
        (122.0, 62.0, 25.0, 4.40),
        (112.0, 110.0, 26.0, 4.10),
        (68.0, 118.0, 24.0, 3.30),
        (20.0, 118.0, 22.0, 2.50),
        (-30.0, 96.0, 20.0, 2.20),
        (110.0, -24.0, 22.0, 2.90),
    ]
    for kx, ky, kr, kh in hills:
        ZZ += kh * np.exp(-((XX - kx) ** 2 + (YY - ky) ** 2) / (2.0 * kr * kr))

    # Dere yatagi hafif cukurlugu (-0.22 m)
    rc_mesh = river_center_x(YY)
    r_mesh_d = np.abs(XX - rc_mesh)
    ZZ -= 0.22 * (1.0 - smoothstep(1.5, 3.6, r_mesh_d))

    # Kritik duz alanlar (Helipadler, kopru ayaklari, binalar ve 8 insanin konumlari/rotalari -> Z=0.00 m!)
    flat_zones = [
        (0.0, 0.0, 8.5), (40.0, 0.0, 5.0), (-7.5, -4.5, 6.0),
        (50.5, 35.5, 3.2),  # Kopru ayaklari tam otursun
        (9.6, 16.0, 4.0), (20.5, 52.0, 4.5), (33.5, 66.0, 4.0),
        (58.0, 34.0, 4.5), (67.5, 64.0, 4.5),
        (5.0, 36.0, 5.0), (26.5, 26.0, 3.8), (45.5, 17.0, 5.0),
        (69.5, 57.5, 4.5),
    ]
    for fx, fy, fr in flat_zones:
        d = np.sqrt((XX - fx) ** 2 + (YY - fy) ** 2)
        ZZ *= smoothstep(fr * 0.65, fr * 1.25, d)

    dZdx = np.gradient(ZZ, gx, axis=1)
    dZdy = np.gradient(ZZ, gy, axis=0)
    NX, NY, NZ = -dZdx, -dZdy, np.ones_like(ZZ)
    NL = np.sqrt(NX * NX + NY * NY + NZ * NZ)
    NX /= NL; NY /= NL; NZ /= NL

    obj_path = os.path.join(tdir, "meshes", "terrain_mesh.obj")
    with open(obj_path, "w") as f:
        f.write("# Realistic 220x220m Urban-Disaster + River-Rural SAR Terrain\n")
        for j in range(ny_verts):
            for i in range(nx_verts):
                f.write(f"v {XX[j, i]:.3f} {YY[j, i]:.3f} {ZZ[j, i]:.4f}\n")
        for j in range(ny_verts):
            vc = (gy[j] - y_min) / span_y
            for i in range(nx_verts):
                uc = (gx[i] - x_min) / span_x
                f.write(f"vt {uc:.5f} {vc:.5f}\n")
        for j in range(ny_verts):
            for i in range(nx_verts):
                f.write(f"vn {NX[j, i]:.4f} {NY[j, i]:.4f} {NZ[j, i]:.4f}\n")
        for j in range(ny_verts - 1):
            for i in range(nx_verts - 1):
                v00 = j * nx_verts + i + 1
                v10 = v00 + 1
                v01 = (j + 1) * nx_verts + i + 1
                v11 = v01 + 1
                f.write(f"f {v00}/{v00}/{v00} {v10}/{v10}/{v10} {v11}/{v11}/{v11}\n")
                f.write(f"f {v00}/{v00}/{v00} {v11}/{v11}/{v11} {v01}/{v01}/{v01}\n")

    write_model_config(tdir, "disaster_terrain", "220x220m Kentsel Deprem + Dere/Kopru/Orman 3B PBR Arazi")
    with open(os.path.join(tdir, "model.sdf"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="disaster_terrain">
    <static>true</static>
    <link name="terrain_link">
      <collision name="terrain_collision">
        <geometry><mesh><uri>model://disaster_terrain/meshes/terrain_mesh.obj</uri></mesh></geometry>
        <surface><friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction></surface>
      </collision>
      <visual name="terrain_visual">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://disaster_terrain/meshes/terrain_mesh.obj</uri></mesh></geometry>
        <material>
          <ambient>1.0 1.0 1.0 1.0</ambient>
          <diffuse>1.0 1.0 1.0 1.0</diffuse>
          <specular>0.22 0.22 0.22 1.0</specular>
          <pbr>
            <metal>
              <albedo_map>model://disaster_terrain/materials/textures/terrain_albedo.png</albedo_map>
              <normal_map>model://disaster_terrain/materials/textures/terrain_normal.png</normal_map>
              <roughness_map>model://disaster_terrain/materials/textures/terrain_roughness.png</roughness_map>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""")
    print("[OK] 220x220m genisletilmis disaster_terrain (80x80m saha + dere yatagi) olusturuldu.")


if __name__ == "__main__":
    build_animated_humans()
    build_pbr_urban_wrappers()
    build_bridge_cabin_tent_bush_rubble()
    build_expanded_disaster_terrain()
