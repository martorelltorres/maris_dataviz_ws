#!/usr/bin/env python3
"""Export the aerial orthophoto of a mission area as a GeoTIFF.

Uses the orthophoto cached by satellite_layer.py for the mission (run the
replay once with satellite:=true first) and writes it as a GeoTIFF in Web
Mercator (EPSG:3857), readable by QGIS-based tools such as IQUAview.
Optionally writes a QGIS project (.qgs) in WGS84 (EPSG:4326) with the
orthophoto and, with --mission, a mission that IQUAview loads with the
project.

With --basemap, a wide-area GeoTIFF (e.g. from export_basemap.py) is added
below the orthophoto.

Usage: export_orthophoto.py MISSION_DIR OUT.tif [--project OUT.qgs [--mission MISSION.xml] [--basemap BASE.tif]]
"""

import argparse
import glob
import json
import os
import sys

from maris_dataviz.common import main_bag, read_first_messages

NAV_TOPIC = '/sparus2/navigator/navigation'
CACHE = os.path.expanduser('~/.ros/maris_dataviz_cache/satellite')


def find_ortho(lat0, lon0):
    """Newest cached orthophoto built for this NED origin."""
    found = []
    for info in glob.glob(os.path.join(CACHE, 'mesh_*', 'ortho.json')):
        g = json.load(open(info))
        if abs(g['lat0'] - lat0) < 1e-7 and abs(g['lon0'] - lon0) < 1e-7:
            found.append((os.path.getmtime(info), info, g))
    return max(found)[1:] if found else (None, None)


def write_geotiff(jpg, g, out):
    from osgeo import gdal, osr
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(g['epsg'])
    src = gdal.Open(jpg)
    dst = gdal.GetDriverByName('GTiff').CreateCopy(out, src, options=['COMPRESS=JPEG', 'TILED=YES'])
    dst.SetGeoTransform([g['x0'], g['res'], 0.0, g['y0'], 0.0, -g['res']])
    dst.SetProjection(srs.ExportToWkt())
    dst.FlushCache()


def write_project(tif, out, mission=None, basemap=None):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from qgis.core import (QgsApplication, QgsCoordinateReferenceSystem, QgsProject, QgsRasterLayer,
                           QgsVectorLayer)
    app = QgsApplication([], False)
    app.initQgis()
    project = QgsProject.instance()
    project.setCrs(QgsCoordinateReferenceSystem('EPSG:4326'))
    if basemap:
        # Wide-area base map below the orthophoto of the mission area.
        base = QgsRasterLayer(basemap, 'Base map')
        if base.isValid():
            project.addMapLayer(base)
        else:
            print('export_orthophoto: QGIS cannot read %s, base map skipped' % basemap)
    layer = QgsRasterLayer(tif, 'Orthophoto')
    if not layer.isValid():
        sys.exit('export_orthophoto: QGIS cannot read %s' % tif)
    project.addMapLayer(layer)
    if mission:
        # Placeholder layer: IQUAview replaces a layer with the custom
        # property mission_xml by the mission it points to.
        m = QgsVectorLayer('LineString?crs=EPSG:4326', os.path.basename(mission), 'memory')
        m.setCustomProperty('mission_xml', mission)
        m.setCustomProperty('visible', True)
        project.addMapLayer(m)
    ok = project.write(out)
    app.exitQgis()
    if not ok:
        sys.exit('export_orthophoto: could not write %s' % out)


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mission_dir')
    p.add_argument('out')
    p.add_argument('--project', default=None, help='also write a QGIS project with the orthophoto')
    p.add_argument('--mission', default=None,
                   help='mission XML that IQUAview loads with the project (needs --project)')
    p.add_argument('--basemap', default=None,
                   help='GeoTIFF added below the orthophoto in the project (e.g. from export_basemap.py)')
    a = p.parse_args()

    nav = read_first_messages(main_bag(a.mission_dir), [NAV_TOPIC]).get(NAV_TOPIC)
    if nav is None:
        sys.exit('export_orthophoto: no navigation in the mission bags')
    info, g = find_ortho(nav.origin.latitude, nav.origin.longitude)
    if info is None:
        sys.exit('export_orthophoto: no cached orthophoto for this mission (replay it once with satellite:=true)')
    write_geotiff(os.path.join(os.path.dirname(info), 'ortho.jpg'), g, a.out)
    print('Orthophoto    : %s (%dx%d px, %.2f m/px, EPSG:%d)' % (a.out, g['width'], g['height'], g['res'], g['epsg']))
    if a.project:
        write_project(os.path.abspath(a.out), a.project, a.mission and os.path.abspath(a.mission),
                      a.basemap and os.path.abspath(a.basemap))
        print('QGIS project  : %s' % a.project)


if __name__ == '__main__':
    main()
