/* SPDX-FileCopyrightText: 2002-2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef __MODELREADER_H__
#define __MODELREADER_H__

#include "GeoCommon.h"

#include "MEM_guardedalloc.h"

/*
 * Virtual class for input file readers
 *
 * @author Tao Ju
 */
class ModelReader {
 public:
  /// Constructor
  ModelReader() = default;

  /// Get next triangle
  virtual Triangle *getNextTriangle() = 0;
  virtual int getNextTriangle(int t[3]) = 0;

  /// Get bounding box
  virtual float getBoundingBox(float origin[3]) const = 0;

  /// Get number of triangles
  virtual int getNumTriangles() const = 0;

  /// Get storage size
  virtual int getMemory() const = 0;

  /// Reset file reading location
  virtual void reset() = 0;

  /// For explicit vertex models
  virtual int getNumVertices() const = 0;

  virtual void getNextVertex(const float v[3]) const = 0;

  virtual void printInfo() const = 0;

  MEM_CXX_CLASS_ALLOC_FUNCS("DUALCON:ModelReader")
};

#endif /* __MODELREADER_H__ */
