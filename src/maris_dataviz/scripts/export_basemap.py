#!/usr/bin/env python3
"""Download an aerial orthophoto base map of a region as a GeoTIFF.

Downloads the XYZ / WMTS tiles of a latitude / longitude box at one zoom
level (PNOA by default, the same source and tile cache as
satellite_layer.py) and writes them as a tiled, JPEG-compressed GeoTIFF in
Web Mercator (EPSG:3857) with overviews, so that QGIS-based tools such as
IQUAview display it smoothly at any scale, without network.

Downloaded tiles are cached: an interrupted run resumes where it stopped.
Tiles that cannot be downloaded and the black (no data) areas of the
source, e.g. open sea outside the coverage, are filled with a sea colour
(--fill).

Default box: Mallorca and Cabrera. Zoom 15 is ~4.8 m/px (Web Mercator).

Usage: export_basemap.py OUT.tif [--zoom 15] [--bbox LAT_MIN LAT_MAX LON_MIN LON_MAX]
                         [--tile-url URL] [--workers 4] [--fill R G B]
"""

import argparse
import hashlib
import math
import os
import sys
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

PNOA_URL = ('https://www.ign.es/wmts/pnoa-ma?request=GetTile&service=WMTS&VERSION=1.0.0'
            '&Layer=OI.OrthoimageCoverage&Style=default&Format=image/jpeg'
            '&TileMatrixSet=GoogleMapsCompatible&TileMatrix={z}&TileRow={y}&TileCol={x}')
CACHE = os.path.expanduser('~/.ros/maris_dataviz_cache/satellite')
NODATA_GREY = (33, 26, 38)  # colour of the PNOA tiles without imagery
HALF = math.pi * 6378137.0  # half of the Web Mercator world width (m)


def tile_xy(lat, lon, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return int(x), int(y)


def fetch(url, z, x, y, retries=3):
    """Path of the cached tile, downloading it if needed; None if unavailable."""
    key = hashlib.md5(url.encode()).hexdigest()[:8]
    path = os.path.join(CACHE, 'tiles', key, str(z), str(x), '%d.jpg' % y)
    if os.path.exists(path):
        return path
    for i in range(retries):
        try:
            req = urllib.request.Request(url.format(z=z, x=x, y=y), headers={'User-Agent': 'maris_dataviz'})
            with urllib.request.urlopen(req, timeout=30) as r:
                data = r.read()
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + '.part', 'wb') as f:
                f.write(data)
            os.rename(path + '.part', path)
            return path
        except urllib.error.HTTPError as e:
            if e.code in (400, 404):
                return None
        except (urllib.error.URLError, OSError):
            pass
        time.sleep(2.0 * (i + 1))
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('out')
    p.add_argument('--zoom', type=int, default=15)
    p.add_argument('--bbox', type=float, nargs=4, default=[39.10, 39.98, 2.30, 3.50],
                   metavar=('LAT_MIN', 'LAT_MAX', 'LON_MIN', 'LON_MAX'))
    p.add_argument('--tile-url', default=PNOA_URL)
    p.add_argument('--workers', type=int, default=4)
    p.add_argument('--fill', type=int, nargs=3, default=[16, 42, 64], metavar=('R', 'G', 'B'),
                   help='colour of the tiles without imagery (default: dark sea blue)')
    a = p.parse_args()

    from osgeo import gdal, osr
    lat0, lat1, lon0, lon1 = a.bbox
    z = a.zoom
    tx0, ty0 = tile_xy(lat1, lon0, z)
    tx1, ty1 = tile_xy(lat0, lon1, z)
    nx, ny = tx1 - tx0 + 1, ty1 - ty0 + 1
    res = 2.0 * HALF / (256 * 2 ** z)
    print('Base map      : zoom %d (%.2f m/px), %dx%d tiles, %dx%d px' % (z, res, nx, ny, nx * 256, ny * 256))

    tiles = [(x, y) for y in range(ty0, ty1 + 1) for x in range(tx0, tx1 + 1)]
    paths, t0 = {}, time.time()
    with ThreadPoolExecutor(a.workers) as pool:
        for i, (xy, path) in enumerate(zip(tiles, pool.map(lambda t: fetch(a.tile_url, z, *t), tiles))):
            paths[xy] = path
            if (i + 1) % 500 == 0 or i + 1 == len(tiles):
                print('  tiles %d / %d (%.0f s)' % (i + 1, len(tiles), time.time() - t0))
                sys.stdout.flush()
    missing = sum(1 for v in paths.values() if v is None)

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    tmp = a.out + '.part'
    ds = gdal.GetDriverByName('GTiff').Create(
        tmp, nx * 256, ny * 256, 3, gdal.GDT_Byte,
        options=['TILED=YES', 'BLOCKXSIZE=256', 'BLOCKYSIZE=256', 'COMPRESS=JPEG',
                 'PHOTOMETRIC=YCBCR', 'JPEG_QUALITY=85', 'BIGTIFF=IF_SAFER'])
    ds.SetGeoTransform([tx0 * 256 * res - HALF, res, 0.0, HALF - ty0 * 256 * res, 0.0, -res])
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(3857)
    ds.SetProjection(srs.ExportToWkt())
    fill = np.empty((256, 256, 3), np.uint8)
    fill[:] = a.fill
    for (x, y), path in paths.items():
        img = cv2.imread(path, cv2.IMREAD_COLOR) if path else None
        if img is None or img.shape[:2] != (256, 256):
            rgb = fill
        else:
            rgb = np.ascontiguousarray(img[:, :, ::-1])
            # No data: black, or the dark grey of the PNOA tiles without
            # imagery (~33, 26, 38), with JPEG noise.
            nodata = (rgb.max(axis=2) < 10) | (np.abs(rgb.astype(int) - NODATA_GREY).max(axis=2) <= 8)
            rgb[nodata] = a.fill
        for b in range(3):
            ds.GetRasterBand(b + 1).WriteArray(rgb[:, :, b], (x - tx0) * 256, (y - ty0) * 256)
    gdal.SetConfigOption('COMPRESS_OVERVIEW', 'JPEG')
    gdal.SetConfigOption('PHOTOMETRIC_OVERVIEW', 'YCBCR')
    ds.BuildOverviews('AVERAGE', [2, 4, 8, 16, 32])
    ds = None
    os.replace(tmp, a.out)
    print('GeoTIFF       : %s (%.0f MB, %d tiles missing)' % (a.out, os.path.getsize(a.out) / 1e6, missing))


if __name__ == '__main__':
    main()
