/* SPDX-FileCopyrightText: 2013 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef LIBMV_C_API_UTILDEFINES_H_
#define LIBMV_C_API_UTILDEFINES_H_

#if defined(_MSC_VER) && _MSC_VER < 1900
#  define __func__ __FUNCTION__
#  define snprintf _snprintf
#endif

#ifdef WITH_LIBMV_GUARDED_ALLOC
#  include "MEM_guardedalloc.h"
#  define LIBMV_NEW(type, ...) MEM_new<type>(__func__, ##__VA_ARGS__)
#  define LIBMV_DELETE(what, type) MEM_delete(reinterpret_cast<type*>(what))
#else
// Need this to keep libmv-capi potentially standalone.
#  define LIBMV_NEW(type, ...) new type(__VA_ARGS__)
#  define LIBMV_DELETE(what, type) delete reinterpret_cast<type*>(what)
#endif

#endif  // LIBMV_C_API_UTILDEFINES_H_
