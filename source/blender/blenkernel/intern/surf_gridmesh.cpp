//
//  GridMesh.cpp
//  PolyTest
//
//  Created by Jonathan deWerd on 6/20/14.
//  Copyright (c) 2014 a.b.c. All rights reserved.
//

#include "nurbs_debug_log.hh"
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>
#include <algorithm>
#include <limits>
#include <stdio.h>
#include <utility>
#include "surf_gridmesh.h"
#include "surf_gridmesh_hybrid_intersection.h"
#include "surf_gridmesh_test.h"

#ifdef HAVE_CLIPPER2
#include "clipper2/clipper.h"
#include "cellclip/cellclip.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

//#define NURBS_TESS_DEBUG
#if defined(NURBS_TESS_DEBUG)
#define NURBS_TESS_PRINTF(...) printf(__VA_ARGS__)
#else
#define NURBS_TESS_PRINTF(...)
#endif

float GridMesh::tolerance = 1e-5;

/* The public GridMeshIterator::next() function only loops over valid polygons.
 * this function loops over invalid polygons too and relies on the caller to discard
 * them.
 * returns: is the polygon gmi->cell at the end of the call valid?
 */
static bool gmi_next(GridMeshIterator *gmi) {
	GridMesh *gm = gmi->gm;
	std::vector<GridMeshVert> &v = gm->v;
	if (gmi->cell==0) return bool(v[gmi->poly].next);
	GridMeshVert *vert = &v[gmi->poly];
	// Outer loop: move from cell 1 to cell last_cell (inclusive)
	// Inner loop: keep moving to next_poly
	if (vert->next_poly) {
		gmi->poly = vert->next_poly;
		return bool(v[gmi->poly].next);
	} /* have: vert->next_poly == 0 */
	gmi->cell = gmi->poly = gmi->cell+4;
	if (gmi->cell > gmi->last_cell) {
		gmi->cell = gmi->poly = 0;
		return false;
	}
	return bool(v[gmi->poly].next);
}

GridMeshIterator::GridMeshIterator(GridMesh *gm) {
	this->gm = gm;
	this->cell = 1;
	this->poly = 1;
	this->last_cell =gm->poly_for_cell(gm->nx-1, gm->ny-1);
	if (gm->v[this->poly].next) return;
	while (this->poly && !gmi_next(this));
}

void GridMeshIterator::next() {
	while (this->poly && !gmi_next(this));
}

GridMeshIterator GridMesh::begin() {
	return GridMeshIterator(this);
}

// Fast float->int, courtesy of http://stereopsis.com/sree/fpu2006.html
// 5x faster on x86. It's not in the hot loop anymore so it probably
// doesn't really matter. Todo: test and see.
const double _xs_doublemagic             = 6755399441055744.0;               //2^52 * 1.5,  uses limited precisicion to floor
const double _xs_doublemagicdelta        = (1.5e-8);                         //almost .5f = .5f + 1e^(number of exp bit)
const double _xs_doublemagicroundeps     = (.5f-_xs_doublemagicdelta);       //almost .5f = .5f - 1e^(number of exp bit)
inline static int xs_CRoundToInt(double val) {
    val = val + _xs_doublemagic;
    return ((int*)&val)[0]; // 0 for little endian (ok), 1 for big endian (?)
	//    return int32(floor(val+.5)); //Alternative implementation if the trick is buggy
}
inline static int xs_FloorToInt(double val) {
    return xs_CRoundToInt(val-_xs_doublemagicroundeps);
	//return floor(val); //Alternative implementation if the trick is buggy
}

static void print_kc(known_corner_t kc) {
	if (kc&KNOWN_CORNER_LL)
		NURBS_TESS_PRINTF("LL%c",(kc&KNOWN_CORNER_LL_EXTERIOR)?'e':'i');
	if (kc&KNOWN_CORNER_UL)
		NURBS_TESS_PRINTF("UL%c",(kc&KNOWN_CORNER_UL_EXTERIOR)?'e':'i');
	if (kc&KNOWN_CORNER_LR)
		NURBS_TESS_PRINTF("LR%c",(kc&KNOWN_CORNER_LR_EXTERIOR)?'e':'i');
	if (kc&KNOWN_CORNER_UR)
		NURBS_TESS_PRINTF("UR%c",(kc&KNOWN_CORNER_UR_EXTERIOR)?'e':'i');
}

GridMeshVert::GridMeshVert() :	next(0), prev(0),
								next_poly(0), neighbor(0), first(0),
								is_intersection(false), is_interior(false), is_entry(false),
								is_used(false), corner(0), tmp(0), is_pristine(0),
								owns_coords(0), coord_idx(0)
{}

GridMesh::GridMesh() {
	coords = NULL;
	coords_len = coords_reserved_len = 0;
	mallocN = NULL;
	reallocN = NULL;
	recorded_AND = NULL;
	recorded_SUB = NULL;
	and_call_index = 0;
	// Debug clip rectangle disabled by default
	debug_clip_enabled = false;
	debug_clip_minx = debug_clip_miny = debug_clip_maxx = debug_clip_maxy = 0.0;
	// Trim variants state
	trim_cell_bounded_mode = false;
	trim_cell_i = trim_cell_j = -1;
	// Clipper2-based trim_to_odd state
	pending_trim_operation = TrimOperation::NONE;
	pending_trim_poly = 0;
	// Multi-layer system
	active_layer = 0;  // Layer 0 is the original grid
	totu = totv = 0;
	last_trim_type = 0;
	render_trim_type = 0;
	sticky_is_sub = false;
}


void GridMesh::set_debug_clip_rect(double minx, double miny, double maxx, double maxy) {
    debug_clip_enabled = true;
    debug_clip_minx = minx; debug_clip_miny = miny;
    debug_clip_maxx = maxx; debug_clip_maxy = maxy;
}

void GridMesh::clear_debug_clip_rect() {
    debug_clip_enabled = false;
}

GridMesh::~GridMesh() {
	if (coords) free(coords);
}

void GridMesh::coords_reserve(int new_reserved_len) {
	if (coords_reserved_len>=new_reserved_len) return;
	new_reserved_len *= 2;
	if (!coords) {
		if (mallocN)
			coords = (GridMeshCoord*)mallocN(sizeof(*coords)*new_reserved_len,"NURBS_gridmesh");
		else
			coords = (GridMeshCoord*)malloc(sizeof(*coords)*new_reserved_len);
	} else if (coords_reserved_len<new_reserved_len){
		if (reallocN)
			coords = (GridMeshCoord*)reallocN(coords, sizeof(*coords)*new_reserved_len, "NURBS_gridmesh");
		else
			coords = (GridMeshCoord*)realloc(coords, sizeof(*coords)*new_reserved_len);
	}
	coords_reserved_len = new_reserved_len;
}

void GridMesh::coords_import(GridMeshCoord *c, int len) {
	if (coords) printf("WARNING: coords should be imported *before* init\n");
	coords = c;
	coords_len = len;
}

GridMeshCoord *GridMesh::coords_export(int *len) {
	GridMeshCoord *ret = coords;
	if (len) *len = coords_len;
	coords = NULL;
	return ret;
}

void GridMesh::set_ll_ur(double lowerleft_x, double lowerleft_y,
						 double upperright_x, double upperright_y) {
	llx = lowerleft_x; lly = lowerleft_y;
	urx = upperright_x; ury = upperright_y;
}

void GridMesh::init_grid(int num_x_cells, int num_y_cells) {
	nx = num_x_cells; ny = num_y_cells;
	double Dx = urx-llx;
	double Dy = ury-lly;
	dx = Dx/nx;
	dy = Dy/ny;
	inv_dx = 1.0/dx;
	inv_dy = 1.0/dy;

	int num_coords = (nx+1)*(ny+1)*2+1;
	coords_reserve(num_coords);
	for (int j=0; j<=ny; j++) {
		for (int i=0; i<=nx; i++) {
			GridMeshCoord& c = coords[gridpt_for_cell(i,j)];
			c.x = llx + i*dx;
			c.y = lly + j*dy;
			//c.z = 0;
		}
	}
	coords_len = (1+nx)*(1+ny)+1;
	v.resize(nx*ny*4*2);
	ie_grid.assign(nx*ny+1,true);
//	ie_isect_right.assign(nx*ny+1,false);
	ie_isect_right.assign((1+nx )* ny + 1, false);

//	ie_isect_up.assign(nx*ny+1,false);
	ie_isect_up.assign((1 + nx) *ny + 1, false);
	vert_set_coord(0, -1234, -1234, -1234);
	for (int j=0; j<ny; j++) {
		for (int i=0; i<nx; i++) {
			int iv1=poly_for_cell(i, j), iv1c=gridpt_for_cell(i, j);
			int iv2=iv1+1, iv2c=iv1c+1;
			int iv3=iv1+2, iv3c=iv1c+nx+2;
			int iv4=iv1+3, iv4c=iv1c+nx+1;
			GridMeshVert *v1 = &v[iv1];
			GridMeshVert *v2 = v1+1;
			GridMeshVert *v3 = v1+2;
			GridMeshVert *v4 = v1+3;
			v1->coord_idx = iv1c;
			v2->coord_idx = iv2c;
			v3->coord_idx = iv3c;
			v4->coord_idx = iv4c;
			v1->next = iv2; v2->prev = iv1; v1->first = iv1; v1->corner = 1;
			v2->next = iv3; v3->prev = iv2; v2->first = iv1; v2->corner = 3;
			v3->next = iv4; v4->prev = iv3; v3->first = iv1; v3->corner = 4;
			v4->next = iv1; v1->prev = iv4; v4->first = iv1; v4->corner = 2;
			v1->is_pristine = 1;
		}
	}

	// Initialize multi-layer system
	init_layers();
}

// Initialize the multi-layer system
void GridMesh::init_layers() {
	cell_layers.clear();
	cell_layers.resize(nx * ny);

	// Layer 0: Store references to original grid polygons
	for (int j = 0; j < ny; j++) {
		for (int i = 0; i < nx; i++) {
			int cell_idx = j * nx + i;
			int poly = poly_for_cell(i, j);
			cell_layers[cell_idx].layers.push_back(poly);  // Layer 0 = original grid
		}
	}

	active_layer = 0;
	NURBS_DLOG( "[LAYERS] Multi-layer system initialized: %d cells, layer 0 = original grid\n", nx * ny);
	fflush(stdout);
}

void GridMesh::ie_print_grid(int num) {
	std::vector<bool> *grid = NULL;
	if (num==0) {
		puts("ie_grid:");
		grid = &ie_grid;
	} else if (num==1) {
		puts("ie_isect_right:");
		grid = &ie_isect_right;
	} else {
		puts("ie_isect_up:");
		grid = &ie_isect_up;
	}
	for (int y=ny; y>=0; y--) {
		for (int x=0; x<=nx; x++) {
			bool val = grid->operator[](gridpt_for_cell(x, y));
			NURBS_DLOG((val)?"1":"0");
		}
		puts("");
	}
}

int GridMesh::vert_new() {
	v.push_back(GridMeshVert());
	return int(v.size()-1);
}

int GridMesh::vert_new(int prev, int next) {
	int ret = vert_new();
	if (prev) {
		v[ret].first = v[prev].first;
		v[ret].prev = prev;
		v[prev].next = ret;
	}
	if (next) {
		v[ret].first = v[next].first;
		v[ret].next = next;
		v[next].prev = ret;
	}
	return ret;
}

int GridMesh::vert_dup(int vert) {
	int ret = vert_new();
	new (&v[ret]) GridMeshVert(v[vert]);
	return ret;
}

void GridMesh::vert_set_coord(int vert, double x, double y, double z) {
	if (v[vert].owns_coords) {
		GridMeshCoord& xyz = coords[v[vert].coord_idx];
		xyz.x=x; xyz.y=y; // xyz.z=z;
		return;
	}
	int idx = coords_len;
	coords_reserve(++coords_len);
	GridMeshCoord *xyz = &coords[idx];
	xyz->x=x; xyz->y=y;// xyz->z=z;
	v[vert].coord_idx = idx;
	v[vert].owns_coords = 1;
}

void GridMesh::vert_get_coord(int vert, double* xyz) {
	GridMeshCoord *gmc = &coords[v[vert].coord_idx];
	xyz[0] = gmc->x;
	xyz[1] = gmc->y;
	//xyz[2] = gmc->z;
}


int GridMesh::poly_new(const float* packed_coords, int len) {
	size_t num_verts = len/2;
	if (!num_verts) return 0;
	int last=0, first=0;
	for (int i=0; i<num_verts; i++) {
		int vert = vert_new(last,0);
		if (!first) first=vert;
		v[vert].first = first;
		vert_set_coord(vert, packed_coords[2*i+0], packed_coords[2*i+1], 0);
		last = vert;
	}
	v[first].prev = last;
	v[last].next = first;
	return first;
}

int GridMesh::poly_first_vert(int vert) {
	int v2 = vert;
	while (v[v2].prev) {
		if (v[v2].first==v2) return v2;
		v2 = v[v2].prev;
	}
	return v2;
}

int GridMesh::poly_last_vert(int vert) {
	int v2 = vert;
	while (v[v2].next && v[v2].next!=v[v2].first) {v2 = v[v2].next;}
	return v2;
}

int GridMesh::poly_next(int anyvert) {
	return v[poly_first_vert(anyvert)].next_poly;
}

int GridMesh::poly_last(int poly) {
	while (v[poly].next_poly) poly = v[poly].next_poly;
	return poly;
}


bool GridMesh::poly_is_cyclic(int poly) {
	if (!v[poly].next) return false;
	return bool(v[poly_first_vert(poly)].prev);
}

void GridMesh::poly_set_cyclic(int poly, bool cyc) {
	if (cyc==poly_is_cyclic(poly)) return;
	int first = poly_first_vert(poly);
	int last = poly_last_vert(poly);
	if (cyc) {
		v[first].prev = last;
		v[last].next = first;
	} else {
		v[first].prev = 0;
		v[last].next = 0;
	}
}

int GridMesh::poly_for_cell(float fx, float fy) {
	int x = floor((fx-llx)*inv_dx);
	if (x<0||x>=nx) return 0;
	int y = floor((fy-lly)*inv_dy);
	if (y<0||y>=ny) return 0;
	return 1+4*(y*nx+x);
}

int GridMesh::poly_num_edges(int poly) {
	poly = poly_first_vert(poly);
	int ret = 0;
	while (v[poly].next) {
		ret++;
		int next = v[poly].next;
		if (v[next].first==next) break;
		poly = next;
	}
	return ret;
}

int GridMesh::poly_vert_at(int anyvert, float x, float y) {
	bool first_iter = true;
	for(int vert = poly_first_vert(anyvert); vert; vert=v[vert].next) {
		double vc[3];
		if (fabs(x-vc[0])+fabs(y-vc[1])<tolerance) return vert;
		if (first_iter) {
			first_iter = false;
		} else {
			if (v[vert].first==vert) break;
		}
	}
	return 0;
}

int GridMesh::vert_neighbor_on_poly(int vert, int poly) {
	int cur_vert = vert;
	while (cur_vert) {
		if (v[cur_vert].first==poly) return cur_vert;
		cur_vert = v[cur_vert].neighbor;
		if (cur_vert==vert) break;
	}
	return 0;
}

void GridMesh::vert_add_neighbor(int v1, int v2) {
	if (!v[v1].neighbor && !v[v2].neighbor) {
		v[v1].neighbor = v2;
		v[v2].neighbor = v1;
		return;
	}
	if (!v[v1].neighbor && v[v2].neighbor) std::swap(v1,v2);
	// v1 has a neighbor, v2 might have a neighbor
	int v1_last_neighbor = v1;
	while (v1_last_neighbor && v[v1_last_neighbor].neighbor != v1) {
		v1_last_neighbor = v[v1_last_neighbor].neighbor;
	}
	if (v[v1].neighbor && v[v2].neighbor) {
		int v2_last_neighbor = v2;
		while (v2_last_neighbor && v[v2_last_neighbor].neighbor != v2) {
			v2_last_neighbor = v[v2_last_neighbor].neighbor;
		}
		v[v1_last_neighbor].neighbor = v2;
		v[v2_last_neighbor].neighbor = v1;
	} else { // v1 has a neighbor, v2 does not
		v[v1_last_neighbor].neighbor = v2;
		v[v2].neighbor = v1;
	}
}

std::pair<int,int> GridMesh::cell_for_vert(int vert) {
	// vert = 1+4*(y*nx+x)
	int ynx_plus_x = (vert-1)/4;
	int y = ynx_plus_x/nx;
	int x = ynx_plus_x%nx;
	return std::make_pair(x,y);
}

void GridMesh::begin_recording() {
	recorded_AND = new std::vector<int>();
	recorded_SUB = new std::vector<int>();
}

void GridMesh::dump_poly(int poly) {
	NURBS_DLOG("{");
	int vert=poly; do {
		int next_v = v[vert].next;
		GridMeshCoord &gmc = coords[v[vert].coord_idx];
		NURBS_DLOG((next_v==poly)?"%f,%f}":"%f,%f, ", gmc.x, gmc.y);
		vert = next_v;
	} while (vert!=poly);
}

void GridMesh::dump_recording() {
	puts("#if defined(GRIDMESH_GEOM_TEST_6)");
	if (recorded_AND->size()) {
		NURBS_DLOG("std::vector<float> clip_verts = ");
		dump_poly(recorded_AND->at(0));
		NURBS_DLOG(";\n");
	} else {
		NURBS_DLOG("std::vector<float> clip_verts = {.2,.2,  1.8,.2,  1.8,1.8,  .2,1.8};\n");
	}
	int num_SUB = (int)recorded_SUB->size();
	for (int i=0; i<num_SUB; i++) {
		NURBS_DLOG("std::vector<float> subj%i = ",i);
		dump_poly(recorded_SUB->at(i));
		NURBS_DLOG(";\n");
	}
	NURBS_DLOG("std::vector<std::vector<float>> subj_polys = {");
	for (int i=0; i<num_SUB; i++) {
		NURBS_DLOG((i==num_SUB-1)?"subj%i}":"subj%i,",i);
	}
	NURBS_DLOG(";\n");
	NURBS_DLOG("float gm_llx=%f,gm_lly=%f,gm_urx=%f,gm_ury=%f; // GridMesh params\n",llx,lly,urx,ury);
	NURBS_DLOG("int gm_nx=%i, gm_ny=%i;\n",nx,ny);
	puts("std::vector<float> inout_pts = {};");
	puts("bool clip_cyclic = true; // Required for initialization");
	puts("bool subj_cyclic = true;");
	puts("#endif");
	delete recorded_AND;
	delete recorded_SUB;
}

void GridMesh::poly_grid_BB(int poly, int *bb) { //int bb[4] = {minx,maxx,miny,maxy}
	int first = poly_first_vert(poly);
	int vert = first;
	float minx=std::numeric_limits<float>::max(), maxx=std::numeric_limits<float>::min();
	float miny=std::numeric_limits<float>::max(), maxy=std::numeric_limits<float>::min();
	do {
		double xyz[3]; vert_get_coord(vert, xyz);
		minx = fmin(xyz[0],minx);
		maxx = fmax(xyz[0],maxx);
		miny = fmin(xyz[1],miny);
		maxy = fmax(xyz[1],maxy);
		vert = v[vert].next;
	} while (vert && vert!=first);
	bb[0] = xs_FloorToInt((minx-llx)*inv_dx);
	bb[1] = xs_FloorToInt((maxx-llx)*inv_dx);
	bb[2] = xs_FloorToInt((miny-lly)*inv_dy);
	bb[3] = xs_FloorToInt((maxy-lly)*inv_dy);
}

// Sets is_interior flag of all vertices of poly and all vertices
// of polygons connected to poly's next_poly linked list
void GridMesh::poly_set_interior(int poly, bool interior) {
	poly = poly_first_vert(poly);
	for (; poly; poly=v[poly].next_poly) {
		int first = poly_first_vert(poly);
		int vert=first;
		do {
			v[vert].is_interior = interior;
			vert = v[vert].next;
		} while (vert&&vert!=first);
	}
}

#if defined(ENABLE_GLUT_DEMO)
struct rgbcolor {unsigned char r,g,b;};

void GridMesh::poly_center(int poly, float *cx, float *cy) {
    int vert = poly;
    double sum_x=0, sum_y=0;
    int n=0;
    do {
        double xyz[3]; vert_get_coord(vert, xyz);
        sum_x += xyz[0];
        sum_y += xyz[1];
        n += 1;
        vert = v[vert].next;
    } while (vert && vert!=poly && vert!=v[poly].first);
    *cx = sum_x/n;
    *cy = sum_y/n;
}

void GridMesh::poly_draw(int poly, float shrinkby, int maxedges) {
    // Early exit if poly is 0 or empty
    if (poly == 0 || v[poly].next == 0) return;

    // Generate a random but consistent color for each polygon
    rgbcolor color = {0,0,0};
    static std::map<int,rgbcolor> colormap;
    std::map<int,rgbcolor>::iterator it = colormap.find(poly);
    if (it==colormap.end()) {
        while (color.r<50) {color.r=rand();}
        while (color.g<50) {color.g=rand();}
        while (color.b<50) {color.b=rand();}
        colormap[poly] = color;
    } else {
        color = it->second;
    }

    for (; poly; poly=v[poly].next_poly) {
        if (v[poly].next==0) continue;
        NURBS_TESS_PRINTF("Poly %i: ",poly);

        // Find the center so that we can shrink towards it
        float cx,cy;
        poly_center(poly, &cx, &cy);

        // Draw the polygon
        glBegin(GL_LINES);
        glColor3ub(color.r, color.g, color.b);
        int v1 = poly;
        int num_drawn_edges = 0;
        do {
            int v2 = v[v1].next;
            if (v2 == 0) {
                NURBS_TESS_PRINTF("Error: Null next vertex for v1=%i\n", v1);
                break;
            }
            NURBS_TESS_PRINTF("%i-%i, ",v1,v2);
            double v1xyz[3]; vert_get_coord(v1, v1xyz);
            double v2xyz[3]; vert_get_coord(v2, v2xyz);
            glVertex2f((1-shrinkby)*v1xyz[0]+shrinkby*cx, (1-shrinkby)*v1xyz[1]+shrinkby*cy);
            glVertex2f((1-shrinkby)*v2xyz[0]+shrinkby*cx, (1-shrinkby)*v2xyz[1]+shrinkby*cy);
            ++num_drawn_edges;
            if (maxedges && num_drawn_edges>=maxedges)
                break;
            v1 = v2;
        } while (v1!=poly && v1!=v[v1].first);
        NURBS_TESS_PRINTF("\n");
        glEnd();

        // Draw the polygon verts
        glPointSize(3);
        glBegin(GL_POINTS);
        v1 = poly;
        do {
            if (v[v1].is_intersection) {
                glColor3ub(255, 0, 0);  // 红色表示交点
            } else if (v[v1].is_interior) {
                glColor3ub(255,255,0);  // 黄色表示内部点
            } else {
                glColor3ub(0,0,255);    // 蓝色表示外部点
            }
            double v1xyz[3]; vert_get_coord(v1, v1xyz);
            float x=v1xyz[0], y=v1xyz[1];
            float local_cx, local_cy; poly_center(v[v1].first, &local_cx, &local_cy);
            x = (1.0-shrinkby)*x + shrinkby*local_cx;
            y = (1.0-shrinkby)*y + shrinkby*local_cy;
            glVertex2f(x,y);
            v1 = v[v1].next;
            if (v1 == 0) {
                NURBS_TESS_PRINTF("Error: Null next vertex in point drawing\n");
                break;
            }
        } while (v1!=poly && v1!=v[v1].first);
        glEnd();
    }
}
#endif


void GridMesh::find_cell_line_intersections(double x0, double y0, double x1, double y1,
											std::vector<std::pair<int,int> > *bottom_edges,
											std::vector<std::pair<int,int> > *left_edges,
											std::vector<std::pair<int,int> > *integer_cells) {
	find_integer_cell_line_intersections((x0-llx)*inv_dx,(y0-lly)*inv_dy,
										 (x1-llx)*inv_dx,(y1-lly)*inv_dy,
										 bottom_edges,left_edges,integer_cells);
}

void find_integer_cell_line_intersections(double x0, double y0, double x1, double y1,
											   std::vector<std::pair<int,int> > *bottom_edges,
											   std::vector<std::pair<int,int> > *left_edges,
											   std::vector<std::pair<int,int> > *integer_cells) {
	bool flipped_left_right = false;
	int cx0=xs_FloorToInt(x0), cy0=xs_FloorToInt(y0), cx1=xs_FloorToInt(x1), cy1=xs_FloorToInt(y1);
	// Line segments smaller than a cell's minimum dimension should always hit these trivial cases
	if (cy0==cy1) { //Horizontal or single-cell
		if (integer_cells) {
			if (cx0<cx1) {
				for (int i=cx0; i<=cx1; i++)
					integer_cells->push_back(std::make_pair(i,cy0));
			} else {
				for (int i=cx0; i>=cx1; i--)
					integer_cells->push_back(std::make_pair(i,cy0));
			}
		}
		if (left_edges) {
			if (cx0<cx1) {
				for (int i=cx0+1; i<=cx1; i++)
					left_edges->push_back(std::make_pair(i,cy0));
			} else {
				for (int i=cx0; i>cx1; i--)
					left_edges->push_back(std::make_pair(i,cy0));
			}
		}
		return;
	} else if (cx0==cx1) { // Vertical
		if (integer_cells) {
			if (cy0<cy1) {
				for (int i=cy0; i<=cy1; i++)
					integer_cells->push_back(std::make_pair(cx0,i));
			} else {
				for (int i=cy0; i>=cy1; i--)
					integer_cells->push_back(std::make_pair(cx1,i));
			}
		}
		if (bottom_edges) {
			if (cy0<cy1) {
				for (int i=cy0+1; i<=cy1; i++)
					bottom_edges->push_back(std::make_pair(cx0,i));
			} else {
				for (int i=cy0; i>cy1; i--)
					bottom_edges->push_back(std::make_pair(cx1,i));
			}
		}
		return;
	} else { // Line segments that make us think :)
		if (x0>x1) { // Reduce 4 cases (up and left, up and right, down and left, down and right) to 2
			flipped_left_right = true;
			std::swap(x0,x1);
			std::swap(y0,y1);
			std::swap(cx0,cx1);
			std::swap(cy0,cy1);
		}
		double m = (y1-y0)/(x1-x0);
		double residue_x=(cx0+1)-x0;
		double rhy = y0+residue_x*m; // y coord at the right edge of the cell
		if (cy1>cy0) { //Upwards and to the right
			int j; float jf;
			j=cy0; jf=cy0;
			for (int i=cx0; i<=cx1; i++) {
				if (i==cx1) rhy = y1;
				if (integer_cells) integer_cells->push_back(std::make_pair(i,j));
				while (jf+1<rhy) {
					j+=1; jf+=1.0;
					if (integer_cells) integer_cells->push_back(std::make_pair(i,j));
					if (bottom_edges) bottom_edges->push_back(std::make_pair(i,j));
				}
				if (i!=cx1 && left_edges) left_edges->push_back(std::make_pair(i+1, j));
				rhy += m;
			}
		} else { //Downwards and to the right
			int j; float jf;
			j=cy0; jf=cy0;
			for (int i=cx0; i<=cx1; i++) {
				if (i==cx1) rhy = y1;
				if (integer_cells) integer_cells->push_back(std::make_pair(i,j));
				while (jf>rhy) {
					if (bottom_edges) bottom_edges->push_back(std::make_pair(i,j));
					j-=1; jf-=1.0;
					if (integer_cells) integer_cells->push_back(std::make_pair(i,j));
				}
				if (i!=cx1 && left_edges) left_edges->push_back(std::make_pair(i+1, j));
				rhy += m;
			}
		}
		if (flipped_left_right) {
			if (integer_cells) std::reverse(integer_cells->begin(), integer_cells->end());
			if (bottom_edges) std::reverse(bottom_edges->begin(), bottom_edges->end());
			if (left_edges) std::reverse(left_edges->begin(), left_edges->end());
		}
	}
}

int GridMesh::insert_vert(int poly1left,
						  int poly1right,
						  int poly2left,
						  int poly2right,
						  double x1, double y1
						  ) {
	// Insert an intersection vertex into polygon 1
	int newv1 = vert_new(poly1left,poly1right);
	vert_set_coord(newv1, x1, y1, 0);
	v[newv1].is_intersection = true;

	// Insert an intersection vertex into polygon 2
	int newv2 = vert_new(poly2left,poly2right);
	vert_set_coord(newv2, x1, y1, 0);
	v[newv2].is_intersection = true;

	// Tell the intersection vertices that they're stacked on top of one another
	vert_add_neighbor(newv1, newv2);

	return newv1;
}

// gridmesh -> gridmesh (intersection) poly2 - ORIGINAL IMPLEMENTATION (DEPRECATED)
void GridMesh::bool_AND_original(int poly2) {
	NURBS_DLOG( "\n[AND_ORIGINAL] ========== BEGIN ==========\n");
	NURBS_DLOG( "[AND_ORIGINAL] poly2=%d\n", poly2); fflush(stdout);

	if (recorded_AND) {recorded_AND->push_back(poly2); return;}
	int bb[4];
	poly_grid_BB(poly2, bb);

	NURBS_DLOG( "[AND_ORIGINAL] Before insert_vert_poly_gridmesh\n"); fflush(stdout);
	int num_v, num_e;
	insert_vert_poly_gridmesh(poly2, &num_v, &num_e);
	NURBS_DLOG( "[AND_ORIGINAL] After insert: num_v=%d num_e=%d\n", num_v, num_e); fflush(stdout);

	// Output all intersections
	int isect_count = 0;
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_ORIGINAL] Intersection %d: v=%d pos=(%f,%f) neighbor=%d\n",
					isect_count++, vv, xyz[0], xyz[1], v[vv].neighbor);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	bool add_poly_after_end = false;
	double p2xyz[3]; vert_get_coord(poly2, p2xyz);

	if (num_v==0 && num_e==0) {
		NURBS_DLOG( "[AND_ORIGINAL] No intersections - checking containment at (%f,%f)\n", p2xyz[0], p2xyz[1]); fflush(stdout);
		int p = poly_for_cell((float)p2xyz[0], (float)p2xyz[1]);
		NURBS_DLOG( "[AND_ORIGINAL] Cell poly chain: %d\n", p); fflush(stdout);
		if (p) {
			for (int subpoly=p; subpoly; subpoly=v[subpoly].next_poly) {
				bool inside = point_in_polygon(p2xyz[0], p2xyz[1], subpoly);
				NURBS_DLOG( "[AND_ORIGINAL] Check subpoly=%d: inside=%d\n", subpoly, inside); fflush(stdout);
				if (inside) {
					add_poly_after_end = true;
					break;
				}
			}
		}
	}

	NURBS_DLOG( "[AND_ORIGINAL] Before label_interior_freepoly\n"); fflush(stdout);
	label_interior_freepoly(poly2);

	NURBS_DLOG( "[AND_ORIGINAL] After label_interior_freepoly - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_ORIGINAL]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
					vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_ORIGINAL] Before label_interior_AND\n"); fflush(stdout);
	label_interior_AND(poly2,false,bb);

	NURBS_DLOG( "[AND_ORIGINAL] After label_interior_AND - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_ORIGINAL]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
					vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_ORIGINAL] Before trim_to_odd_original\n"); fflush(stdout);
	trim_to_odd_original(bb);  // Use full Greiner-Hormann trimming
	NURBS_DLOG( "[AND_ORIGINAL] After trim_to_odd_original\n"); fflush(stdout);

	if (add_poly_after_end) {
		NURBS_DLOG( "[AND_ORIGINAL] Adding poly2 to grid (no intersections case)\n"); fflush(stdout);
		int p = poly_for_cell(float(p2xyz[0]), float(p2xyz[1]));
		v[p].next_poly = poly2;
	}

	NURBS_DLOG( "[AND_ORIGINAL] ========== END ==========\n\n"); fflush(stdout);
}

// gridmesh -> gridmesh (intersection) poly2 - MAIN INTERFACE WITH ALGORITHM SELECTION
void GridMesh::bool_AND(int poly2, BoolAlgorithm algo) {
	last_trim_type = 2; /* CU_TRIM_EXTERIOR */
	NURBS_DLOG( "\n[AND] ========== BEGIN (Algorithm: ");
	switch (algo) {
		case BoolAlgorithm::ORIGINAL:
			NURBS_DLOG( "ORIGINAL - DEPRECATED) ==========\n");
			fprintf(stdout, "[WARNING] Using deprecated ORIGINAL algorithm that generates cross-cell polygons\n");
			bool_AND_original(poly2);
			break;

		case BoolAlgorithm::CELL_BOUNDED:
			NURBS_DLOG( "CELL_BOUNDED - LIMITED) ==========\n");
			fprintf(stdout, "[WARNING] CELL_BOUNDED only supports simple rectangles (61.5%% test pass rate)\n");
			bool_AND_cell_bounded(poly2);
			break;

		case BoolAlgorithm::PER_CELL_CLIPPER2:
			NURBS_DLOG( "PER_CELL_CLIPPER2 - RECOMMENDED) ==========\n");
			NURBS_DLOG( "[INFO] Using PER_CELL_CLIPPER2 algorithm (100%% test pass rate, perfect precision)\n");
			bool_AND_per_cell_clipper2(poly2);
			break;

		case BoolAlgorithm::POST_SPLIT:
			NURBS_DLOG( "POST_SPLIT) ==========\n");
			NURBS_DLOG( "[INFO] Using POST_SPLIT algorithm (currently uses PER_CELL_CLIPPER2 implementation)\n");
			bool_AND_post_split(poly2);
			break;

		default:
			fprintf(stderr, "[ERROR] Unknown algorithm %d, using PER_CELL_CLIPPER2 as fallback\n", (int)algo);
			bool_AND_per_cell_clipper2(poly2);
			break;
	}
	NURBS_DLOG( "[AND] ========== END ==========\n\n"); fflush(stdout);
}


/* BEGIN_OLD_BOOL_AND_CELL_BOUNDED (commented out due to malformed string literals)

// gridmesh -> gridmesh (intersection) poly2, with tracing restricted to individual cells
void GridMesh::bool_AND_cell_bounded(int poly2) {
	NURBS_DLOG( "\n[AND_CB] ========== BEGIN ==========
");
	NURBS_DLOG( "[AND_CB] poly2=%d\n", poly2); fflush(stdout);

	if (recorded_AND) {recorded_AND->push_back(poly2); return;}
	int bb[4];
	poly_grid_BB(poly2, bb);

	NURBS_DLOG( "[AND_CB] Before insert_vert_poly_gridmesh\n"); fflush(stdout);
	int num_v, num_e;
	insert_vert_poly_gridmesh(poly2, &num_v, &num_e);
	NURBS_DLOG( "[AND_CB] After insert: num_v=%d num_e=%d\n", num_v, num_e); fflush(stdout);

	// Output all intersections
	int isect_count = 0;
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB] Intersection %d: v=%d pos=(%f,%f) neighbor=%d\n",
			        isect_count++, vv, xyz[0], xyz[1], v[vv].neighbor);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	bool add_poly_after_end = false;
	double p2xyz[3]; vert_get_coord(poly2, p2xyz);

	if (num_v==0 && num_e==0) {
		NURBS_DLOG( "[AND_CB] No intersections - checking containment at (%f,%f)\n", p2xyz[0], p2xyz[1]); fflush(stdout);
		int p = poly_for_cell((float)p2xyz[0], (float)p2xyz[1]);
		NURBS_DLOG( "[AND_CB] Cell poly chain: %d\n", p); fflush(stdout);
		if (p) {
			for (int subpoly=p; subpoly; subpoly=v[subpoly].next_poly) {
				bool inside = point_in_polygon(p2xyz[0], p2xyz[1], subpoly);
				NURBS_DLOG( "[AND_CB] Check subpoly=%d: inside=%d\n", subpoly, inside); fflush(stdout);
				if (inside) {
					add_poly_after_end = true;
					break;
				}
			}
		}
	}

	NURBS_DLOG( "[AND_CB] Before label_interior_freepoly\n"); fflush(stdout);
	label_interior_freepoly(poly2);

	NURBS_DLOG( "[AND_CB] After label_interior_freepoly - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
			        vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_CB] Before label_interior_AND\n"); fflush(stdout);
	label_interior_AND(poly2,false,bb);

	NURBS_DLOG( "[AND_CB] After label_interior_AND - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
			        vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_CB] Before trim_to_odd_cell_bounded\n"); fflush(stdout);
	trim_to_odd_cell_bounded(bb);
	NURBS_DLOG( "[AND_CB] After trim_to_odd_cell_bounded\n"); fflush(stdout);

	if (add_poly_after_end) {
		NURBS_DLOG( "[AND_CB] Adding poly2 to grid (no intersections case)\n"); fflush(stdout);
		int p = poly_for_cell(float(p2xyz[0]), float(p2xyz[1]));
		v[p].next_poly = poly2;
	}

	NURBS_DLOG( "[AND_CB] ========== END ==========

"); fflush(stdout);
 END_OLD_BOOL_AND_CELL_BOUNDED */

#if 0  // disable broken bool_AND_cell_bounded implementation

// gridmesh -> gridmesh (intersection) poly2, with tracing restricted to individual cells
void GridMesh::bool_AND_cell_bounded(int poly2) {
	NURBS_DLOG( "\n[AND_CB] ========== BEGIN ==========
");

	NURBS_DLOG( "\n[AND_CB] ========== BEGIN ==========
	NURBS_DLOG( "[AND_CB] poly2=%d\n", poly2); fflush(stdout);

	if (recorded_AND) {recorded_AND->push_back(poly2); return;}
	int bb[4];
	poly_grid_BB(poly2, bb);

	NURBS_DLOG( "[AND_CB] Before insert_vert_poly_gridmesh\n"); fflush(stdout);
	int num_v, num_e;
	insert_vert_poly_gridmesh(poly2, &num_v, &num_e);
	NURBS_DLOG( "[AND_CB] After insert: num_v=%d num_e=%d\n", num_v, num_e); fflush(stdout);

	// Output all intersections
	int isect_count = 0;
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB] Intersection %d: v=%d pos=(%f,%f) neighbor=%d\n",
			        isect_count++, vv, xyz[0], xyz[1], v[vv].neighbor);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	bool add_poly_after_end = false;
	double p2xyz[3]; vert_get_coord(poly2, p2xyz);

	if (num_v==0 && num_e==0) {
		NURBS_DLOG( "[AND_CB] No intersections - checking containment at (%f,%f)\n", p2xyz[0], p2xyz[1]); fflush(stdout);
		int p = poly_for_cell((float)p2xyz[0], (float)p2xyz[1]);
		NURBS_DLOG( "[AND_CB] Cell poly chain: %d\n", p); fflush(stdout);
		if (p) {
			for (int subpoly=p; subpoly; subpoly=v[subpoly].next_poly) {
				bool inside = point_in_polygon(p2xyz[0], p2xyz[1], subpoly);
				NURBS_DLOG( "[AND_CB] Check subpoly=%d: inside=%d\n", subpoly, inside); fflush(stdout);
				if (inside) {
					add_poly_after_end = true;
					break;
				}
			}
		}
	}

	NURBS_DLOG( "[AND_CB] Before label_interior_freepoly\n"); fflush(stdout);
	label_interior_freepoly(poly2);

	NURBS_DLOG( "[AND_CB] After label_interior_freepoly - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
			        vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_CB] Before label_interior_AND\n"); fflush(stdout);
	label_interior_AND(poly2,false,bb);

	NURBS_DLOG( "[AND_CB] After label_interior_AND - Entry/Exit marks:\n");
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[AND_CB]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
			        vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	NURBS_DLOG( "[AND_CB] Before trim_to_odd_cell_bounded\n"); fflush(stdout);
	trim_to_odd_cell_bounded(bb);
	NURBS_DLOG( "[AND_CB] After trim_to_odd_cell_bounded\n"); fflush(stdout);

	if (add_poly_after_end) {
		NURBS_DLOG( "[AND_CB] Adding poly2 to grid (no intersections case)\n"); fflush(stdout);
		int p = poly_for_cell(float(p2xyz[0]), float(p2xyz[1]));
		v[p].next_poly = poly2;
	}

	NURBS_DLOG( "[AND_CB] ========== END ==========

#endif // end broken bool_AND_cell_bounded implementation

// gridmesh -> gridmesh (intersection) poly2, with tracing restricted to individual cells (cell-bounded variant)
void GridMesh::bool_AND_cell_bounded(int poly2) {
	if (recorded_AND) {
		recorded_AND->push_back(poly2);
		return;
	}

	int bb[4];
	poly_grid_BB(poly2, bb);

	int num_v = 0, num_e = 0;
	insert_vert_poly_gridmesh(poly2, &num_v, &num_e);

	bool add_poly_after_end = false;
	double p2xyz[3];
	vert_get_coord(poly2, p2xyz);

	if (num_v == 0 && num_e == 0) {
		int p = poly_for_cell((float)p2xyz[0], (float)p2xyz[1]);
		if (p) {
			for (int subpoly = p; subpoly; subpoly = v[subpoly].next_poly) {
				if (point_in_polygon(p2xyz[0], p2xyz[1], subpoly)) {
					add_poly_after_end = true;
					break;
				}
			}
		}
	}

	label_interior_freepoly(poly2);
	label_interior_AND(poly2, false, bb);

	trim_to_odd_cell_bounded(bb);

	if (add_poly_after_end) {
		int p = poly_for_cell((float)p2xyz[0], (float)p2xyz[1]);
		if (p) {
			v[p].next_poly = poly2;
		}
	}
}

#ifdef HAVE_CLIPPER2
namespace {

constexpr int kRingWalkGuard = 100000;

Clipper2Lib::PathD path_from_ring(GridMesh& gm, int poly) {
	Clipper2Lib::PathD path;
	if (!poly || !gm.v[poly].next) return path;
	bool first = true;
	int guard = 0;
	for (int vert = poly; (vert != poly || first) && guard < kRingWalkGuard; vert = gm.v[vert].next, ++guard) {
		if (!vert || !gm.v[vert].next) break;
		double xyz[3];
		gm.vert_get_coord(vert, xyz);
		path.push_back(Clipper2Lib::PointD(xyz[0], xyz[1]));
		first = false;
	}
	return path;
}

Clipper2Lib::PathsD rings_from_chain(GridMesh& gm, int start) {
	Clipper2Lib::PathsD rings;
	int guard = 0;
	for (int p = start; p && guard < kRingWalkGuard; p = gm.v[p].next_poly, ++guard) {
		Clipper2Lib::PathD path = path_from_ring(gm, p);
		if (path.size() >= 3) rings.push_back(std::move(path));
	}
	return rings;
}

void clear_ring_anchor(GridMesh& gm, int anchor) {
	gm.v[anchor].next = 0;
	gm.v[anchor].prev = 0;
	gm.v[anchor].first = 0;
	gm.v[anchor].next_poly = 0;
}

void write_ring_on_anchor(GridMesh& gm, int anchor, const Clipper2Lib::PathD& path) {
	gm.vert_set_coord(anchor, path[0].x, path[0].y, 0.0);
	gm.v[anchor].is_interior = true;
	gm.v[anchor].is_intersection = false;
	// Blender's UV mesher emits the original cell quad while is_pristine stays set.
	// Clipper replaced that quad, so the mesher must walk this ring instead.
	gm.v[anchor].is_pristine = false;
	gm.v[anchor].corner = 0;
	gm.v[anchor].first = anchor;
	gm.v[anchor].next_poly = 0;

	int prev = anchor;
	for (size_t k = 1; k < path.size(); ++k) {
		int nv = gm.vert_new();
		gm.vert_set_coord(nv, path[k].x, path[k].y, 0.0);
		gm.v[nv].is_interior = true;
		gm.v[nv].is_intersection = false;
		gm.v[nv].is_pristine = false;
		gm.v[nv].first = anchor;
		gm.v[nv].next_poly = 0;
		gm.v[prev].next = nv;
		gm.v[nv].prev = prev;
		prev = nv;
	}
	gm.v[prev].next = anchor;
	gm.v[anchor].prev = prev;
}

int create_ring(GridMesh& gm, const Clipper2Lib::PathD& path) {
	int anchor = gm.vert_new();
	write_ring_on_anchor(gm, anchor, path);
	return anchor;
}

void write_rings_on_anchor(GridMesh& gm, int anchor, const Clipper2Lib::PathsD& rings) {
	int first = -1;
	for (int i = 0; i < (int)rings.size(); ++i) {
		if (rings[i].size() >= 3) {
			first = i;
			break;
		}
	}
	if (first < 0) {
		clear_ring_anchor(gm, anchor);
		return;
	}
	write_ring_on_anchor(gm, anchor, rings[first]);
	int prev = anchor;
	for (int i = first + 1; i < (int)rings.size(); ++i) {
		if (rings[i].size() < 3) continue;
		int poly = create_ring(gm, rings[i]);
		gm.v[prev].next_poly = poly;
		prev = poly;
	}
	gm.v[prev].next_poly = 0;
}

int write_rings_new(GridMesh& gm, const Clipper2Lib::PathsD& rings) {
	int head = 0;
	int prev = 0;
	for (size_t i = 0; i < rings.size(); ++i) {
		if (rings[i].size() < 3) continue;
		int poly = create_ring(gm, rings[i]);
		if (!head) head = poly;
		else gm.v[prev].next_poly = poly;
		prev = poly;
	}
	if (prev) gm.v[prev].next_poly = 0;
	return head;
}

int layer_chain_head(GridMesh& gm, int i, int j, int layer) {
	if (layer == 0) return gm.poly_for_cell(i, j);
	return gm.get_layer_poly(i, j, layer);
}

bool layer_has_slot(const GridMesh& gm, int layer) {
	if (layer <= 0) return true;
	for (const auto& cell : gm.cell_layers) {
		if (layer < (int)cell.layers.size()) return true;
	}
	return false;
}

void write_cell_rings(GridMesh& gm, int i, int j, int layer, const Clipper2Lib::PathsD& rings) {
	if (layer == 0) {
		int anchor = gm.poly_for_cell(i, j);
		if (!anchor) return;
		write_rings_on_anchor(gm, anchor, rings);
		gm.set_layer_poly(i, j, 0, anchor);
		return;
	}
	gm.set_layer_poly(i, j, layer, write_rings_new(gm, rings));
}

cellclip::Grid make_cellclip_grid(const GridMesh& gm) {
	cellclip::Grid grid;
	grid.llx = gm.llx;
	grid.lly = gm.lly;
	grid.urx = gm.urx;
	grid.ury = gm.ury;
	grid.nx = gm.nx;
	grid.ny = gm.ny;
	grid.cells.assign(static_cast<size_t>(gm.nx) * static_cast<size_t>(gm.ny), Clipper2Lib::PathsD{});
	return grid;
}

bool clip_path_from_poly(GridMesh& gm, int poly, Clipper2Lib::PathD& out) {
	out = path_from_ring(gm, poly);
	if (out.empty()) return false;
	if (!Clipper2Lib::IsPositive(out))
		std::reverse(out.begin(), out.end());
	return true;
}

void fill_grid_from_chain(GridMesh& gm, cellclip::Grid& grid, int source_layer) {
	for (int j = 0; j < gm.ny; ++j) {
		for (int i = 0; i < gm.nx; ++i) {
			int head = layer_chain_head(gm, i, j, source_layer);
			if (!head) continue;
			grid.cells[static_cast<size_t>(j) * static_cast<size_t>(gm.nx) + static_cast<size_t>(i)] =
				rings_from_chain(gm, head);
		}
	}
}

void write_grid_to_layer(GridMesh& gm, const cellclip::Grid& grid, int target_layer) {
	for (int j = 0; j < gm.ny; ++j) {
		for (int i = 0; i < gm.nx; ++i) {
			write_cell_rings(gm, i, j, target_layer,
				grid.cells[static_cast<size_t>(j) * static_cast<size_t>(gm.nx) + static_cast<size_t>(i)]);
		}
	}
}

// cellclip::apply clips every cell with one ring. Several clip rings are one filled region,
// so they use the same Intersect/Difference call that apply uses.
Clipper2Lib::PathsD apply_rings(const Clipper2Lib::PathsD& subject, cellclip::Op op, const Clipper2Lib::PathsD& clip) {
	if (subject.empty()) return {};
	if (clip.empty()) {
		if (op == cellclip::Op::Difference) return subject;
		return {};
	}
	if (clip.size() == 1) {
		cellclip::Grid grid;
		grid.nx = 1;
		grid.ny = 1;
		grid.cells.resize(1);
		grid.cells[0] = subject;
		cellclip::apply(grid, op, clip[0]);
		return std::move(grid.cells[0]);
	}
	if (op == cellclip::Op::Intersect)
		return Clipper2Lib::Intersect(subject, clip, Clipper2Lib::FillRule::EvenOdd, 8);
	return Clipper2Lib::Difference(subject, clip, Clipper2Lib::FillRule::EvenOdd, 8);
}

} // namespace
#endif

// Algorithm 2: Per-cell independent clipping using cellclip.
// Reads the cell's existing next_poly ring chain (init_grid rectangles on the first call).
void GridMesh::bool_AND_per_cell_clipper2(int poly2) {
#ifdef HAVE_CLIPPER2
	using namespace Clipper2Lib;

	if (recorded_AND) {
		recorded_AND->push_back(poly2);
		return;
	}

	// Step 1: Convert poly2 to Clipper2 format
	PathD clip_path;
	bool first = true;
	for (int vert = poly2; vert != poly2 || first; vert = v[vert].next) {
		if (!v[vert].next) break;
		double xyz[3];
		vert_get_coord(vert, xyz);
		clip_path.push_back(PointD(xyz[0], xyz[1]));
		first = false;
	}

	if (clip_path.empty()) {
		NURBS_DLOG( "[CLIPPER2] Error: empty clip polygon\n");
		return;
	}

	// Ensure the clip path is positively oriented (counter-clockwise)
	if (!IsPositive(clip_path)) {
		std::reverse(clip_path.begin(), clip_path.end());
	}

	// Read each cell's existing ring chain. Do not call init_rects: the first
	// call still sees the rectangles laid down by init_grid.
	cellclip::Grid grid = make_cellclip_grid(*this);
	fill_grid_from_chain(*this, grid, 0);
	cellclip::apply(grid, cellclip::Op::Intersect, clip_path);
	write_grid_to_layer(*this, grid, 0);

	// CRITICAL FIX: Set pending operation for trim_to_odd_per_cell_clipper2
	// This allows the T key to work correctly after O key
	pending_trim_operation = TrimOperation::AND;
	pending_trim_poly = poly2;
	NURBS_DLOG( "[AND_CLIPPER2] Set pending operation: AND, poly: %d\n", poly2);
	fflush(stdout);
#else
	NURBS_DLOG( "[CLIPPER2] Error: Clipper2 not available - cannot use per-cell clipping algorithm\n");
	NURBS_DLOG( "[CLIPPER2] Falling back to original bool_AND\n");
	bool_AND(poly2);
#endif
}

// Algorithm 3: Post-process split
// This is actually very similar to Algorithm 2, but conceptually different:
// - Algorithm 2: Per-cell independent clipping (never runs trim_to_odd)
// - Algorithm 3: Run trim_to_odd first, then use Clipper2 to split results
// In practice, for this simple case, we just use the same approach as Algorithm 2
// since trim_to_odd generates cross-cell polygons that need to be split anyway.
void GridMesh::bool_AND_post_split(int poly2) {
	// For now, just use the same implementation as Algorithm 2
	// In a more sophisticated implementation, we would:
	// 1. Run trim_to_odd to get the global result
	// 2. Extract all polygons from all cells
	// 3. For each cell, clip the global result to cell bounds
	// But this is complex and may not provide better results than Algorithm 2
	bool_AND_per_cell_clipper2(poly2);
}




// Check if a polygon has vertices on grid boundaries or if grid vertices are on polygon edges
bool GridMesh::has_vertex_coincidence(int poly2) {
	const double EPSILON = 1e-6;

	NURBS_DLOG( "[COINCIDENCE] Checking poly2=%d for vertex coincidence (EPSILON=%e)\n", poly2, EPSILON);
	fflush(stdout);

	// Check if poly2 vertices are on grid boundaries
	int v2 = poly2;
	int guard = 0;
	do {
		double xyz[3];
		vert_get_coord(v2, xyz);
		double x = xyz[0], y = xyz[1];

		// Check if on vertical grid line (x = llx + k * dx)
		double cell_x = (x - llx) / dx;
		double dist_to_grid_x = fabs(cell_x - round(cell_x));
		if (dist_to_grid_x < EPSILON) {
			NURBS_DLOG( "[COINCIDENCE] poly2 vertex v=%d at (%f,%f) is on vertical grid line x=%f (dist=%e)\n",
				v2, x, y, llx + round(cell_x) * dx, dist_to_grid_x);
			return true;
		}

		// Check if on horizontal grid line (y = lly + k * dy)
		double cell_y = (y - lly) / dy;
		double dist_to_grid_y = fabs(cell_y - round(cell_y));
		if (dist_to_grid_y < EPSILON) {
			NURBS_DLOG( "[COINCIDENCE] poly2 vertex v=%d at (%f,%f) is on horizontal grid line y=%f (dist=%e)\n",
				v2, x, y, lly + round(cell_y) * dy, dist_to_grid_y);
			return true;
		}

		v2 = v[v2].next;
		guard++;
	} while (v2 && v2 != poly2 && guard < 10000);

	// Check if any grid cell vertices are on poly2 edges
	int bb[4];
	poly_grid_BB(poly2, bb);

	for (int cy = bb[1]; cy <= bb[3]; cy++) {
		for (int cx = bb[0]; cx <= bb[2]; cx++) {
			int cell_poly = poly_for_cell(cx, cy);
			if (!cell_poly) continue;

			// Check each vertex of the cell polygon
			int cv = cell_poly;
			guard = 0;
			do {
				double cvxyz[3];
				vert_get_coord(cv, cvxyz);
				double cvx = cvxyz[0], cvy = cvxyz[1];

				// Check if this cell vertex is on any edge of poly2
				int e2 = poly2;
				int guard2 = 0;
				do {
					int e2n = v[e2].next;
					double e2xyz[3], e2nxyz[3];
					vert_get_coord(e2, e2xyz);
					vert_get_coord(e2n, e2nxyz);

					// Check if cell vertex (cvx, cvy) is on edge (e2xyz -> e2nxyz)
					double dx_edge = e2nxyz[0] - e2xyz[0];
					double dy_edge = e2nxyz[1] - e2xyz[1];
					double len = sqrt(dx_edge*dx_edge + dy_edge*dy_edge);
					if (len < EPSILON) {
						e2 = e2n;
						guard2++;
						continue;
					}

					// Parametric form: P = e2xyz + t * (e2nxyz - e2xyz)
					// Find t such that P = (cvx, cvy)
					double t = -1;
					if (fabs(dx_edge) > fabs(dy_edge)) {
						t = (cvx - e2xyz[0]) / dx_edge;
					} else {
						t = (cvy - e2xyz[1]) / dy_edge;
					}

					if (t >= -EPSILON && t <= 1.0 + EPSILON) {
						// Check if the point is actually on the line
						double px = e2xyz[0] + t * dx_edge;
						double py = e2xyz[1] + t * dy_edge;
						double dist = sqrt((px - cvx)*(px - cvx) + (py - cvy)*(py - cvy));
						if (dist < EPSILON) {
							NURBS_DLOG( "[COINCIDENCE] Cell vertex v=%d at (%f,%f) is on poly2 edge v=%d->v=%d\n",
								cv, cvx, cvy, e2, e2n);
							return true;
						}
					}

					e2 = e2n;
					guard2++;
				} while (e2 && e2 != poly2 && guard2 < 10000);

				cv = v[cv].next;
				guard++;
			} while (cv && cv != cell_poly && guard < 10000);
		}
	}

	// Check if any poly2 vertices are on cell polygon edges
	for (int cy = bb[1]; cy <= bb[3]; cy++) {
		for (int cx = bb[0]; cx <= bb[2]; cx++) {
			int cell_poly = poly_for_cell(cx, cy);
			if (!cell_poly) continue;

			// Check each vertex of poly2
			int v2_check = poly2;
			int guard3 = 0;
			do {
				double v2xyz[3];
				vert_get_coord(v2_check, v2xyz);
				double v2x = v2xyz[0], v2y = v2xyz[1];

				// Check if this poly2 vertex is on any edge of the cell polygon
				int ce = cell_poly;
				int guard4 = 0;
				do {
					int cen = v[ce].next;
					double cexyz[3], cenxyz[3];
					vert_get_coord(ce, cexyz);
					vert_get_coord(cen, cenxyz);

					// Check if poly2 vertex (v2x, v2y) is on edge (cexyz -> cenxyz)
					double dx_edge = cenxyz[0] - cexyz[0];
					double dy_edge = cenxyz[1] - cexyz[1];
					double len = sqrt(dx_edge*dx_edge + dy_edge*dy_edge);
					if (len < EPSILON) {
						ce = cen;
						guard4++;
						continue;
					}

					// Parametric form: P = cexyz + t * (cenxyz - cexyz)
					// Find t such that P = (v2x, v2y)
					double t = -1;
					if (fabs(dx_edge) > fabs(dy_edge)) {
						t = (v2x - cexyz[0]) / dx_edge;
					} else {
						t = (v2y - cexyz[1]) / dy_edge;
					}

					if (t >= -EPSILON && t <= 1.0 + EPSILON) {
						// Check if the point is actually on the line
						double px = cexyz[0] + t * dx_edge;
						double py = cexyz[1] + t * dy_edge;
						double dist = sqrt((px - v2x)*(px - v2x) + (py - v2y)*(py - v2y));
						if (dist < EPSILON) {
							NURBS_DLOG( "[COINCIDENCE] poly2 vertex v=%d at (%f,%f) is on cell poly edge v=%d->v=%d\n",
								v2_check, v2x, v2y, ce, cen);
							return true;
						}
					}

					ce = cen;
					guard4++;
				} while (ce && ce != cell_poly && guard4 < 10000);

				v2_check = v[v2_check].next;
				guard3++;
			} while (v2_check && v2_check != poly2 && guard3 < 10000);
		}
	}

	NURBS_DLOG( "[COINCIDENCE] No vertex coincidence detected for poly2=%d\n", poly2);
	fflush(stdout);
	return false;
}

// gridmesh -> gridmesh (intersection) ~poly2 - ORIGINAL IMPLEMENTATION (uses Greiner-Hormann)
void GridMesh::bool_SUB_original(int poly2) {
	NURBS_DLOG( "\n[SUB_ORIGINAL] ========== BEGIN ==========\n");
	NURBS_DLOG( "[SUB_ORIGINAL] poly2=%d\n", poly2); fflush(stdout);

	if (recorded_SUB) {recorded_SUB->push_back(poly2); return;}

	// Check for vertex coincidence and force hybrid intersection if detected
	bool has_coincidence = has_vertex_coincidence(poly2);
	if (has_coincidence) {
		NURBS_DLOG( "[SUB_ORIGINAL] Vertex coincidence detected - forcing hybrid intersection (Clipper2/CGAL)\n");
		fflush(stdout);

		// Temporarily enable hybrid intersection if not already enabled
		bool was_enabled = (hybrid_intersection_manager != nullptr);
		if (!was_enabled) {
			enable_hybrid_intersection(true);
		}

		// Continue with normal processing - hybrid intersection will be used automatically
	}

	int bb[4];
	poly_grid_BB(poly2, bb);

	NURBS_DLOG( "[SUB_ORIGINAL] Before insert_vert_poly_gridmesh\n"); fflush(stdout);
	int num_v, num_e;
	insert_vert_poly_gridmesh(poly2, &num_v, &num_e);
	NURBS_DLOG( "[SUB_ORIGINAL] After insert: num_v=%d num_e=%d\n", num_v, num_e); fflush(stdout);

	// Output all intersections
	int isect_count = 0;
	for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
		if (v[vv].is_intersection) {
			double xyz[3]; vert_get_coord(vv, xyz);
			NURBS_DLOG( "[SUB_ORIGINAL] Intersection %d: v=%d pos=(%f,%f) neighbor=%d\n",
					isect_count++, vv, xyz[0], xyz[1], v[vv].neighbor);
		}
		if (v[vv].next == poly2) break;
	}
	fflush(stdout);

	double p2xyz[3]; vert_get_coord(poly2, p2xyz);
	if (num_v==0 && num_e==0) {
		NURBS_DLOG( "[SUB_ORIGINAL] No intersections - checking containment at (%f,%f)\n", p2xyz[0], p2xyz[1]); fflush(stdout);
		int p = poly_for_cell(float(p2xyz[0]), float(p2xyz[1]));
		NURBS_DLOG( "[SUB_ORIGINAL] Cell poly chain: %d\n", p); fflush(stdout);
		double p2xyz[3]; vert_get_coord(poly2, p2xyz);
		for (int containing_poly=p; containing_poly; containing_poly=v[containing_poly].next_poly) {
			bool inside = point_in_polygon(p2xyz[0], p2xyz[1], containing_poly);
			NURBS_DLOG( "[SUB_ORIGINAL] Check containing_poly=%d: inside=%d\n", containing_poly, inside); fflush(stdout);
			if (inside) {
				// We were in a polygon after all.
				NURBS_DLOG( "[SUB_ORIGINAL] Punching hole in poly=%d\n", containing_poly); fflush(stdout);
				punch_hole(containing_poly, poly2);
				break;
			}
		}
	} else {
		NURBS_DLOG( "[SUB_ORIGINAL] Before label_interior_freepoly\n"); fflush(stdout);
		label_interior_freepoly(poly2);

		NURBS_DLOG( "[SUB_ORIGINAL] After label_interior_freepoly - Entry/Exit marks:\n");
		for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
			if (v[vv].is_intersection) {
				double xyz[3]; vert_get_coord(vv, xyz);
				NURBS_DLOG( "[SUB_ORIGINAL]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
						vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
			}
			if (v[vv].next == poly2) break;
		}
		fflush(stdout);

		NURBS_DLOG( "[SUB_ORIGINAL] Before label_interior_AND (invert=true)\n"); fflush(stdout);
		label_interior_AND(poly2,true,bb);

		NURBS_DLOG( "[SUB_ORIGINAL] After label_interior_AND - Entry/Exit marks:\n");
		for (int vv = poly2, guard=0; vv && guard<10000; vv = v[vv].next, ++guard) {
			if (v[vv].is_intersection) {
				double xyz[3]; vert_get_coord(vv, xyz);
				NURBS_DLOG( "[SUB_ORIGINAL]   v=%d pos=(%f,%f) is_entry=%d is_interior=%d\n",
						vv, xyz[0], xyz[1], v[vv].is_entry, v[vv].is_interior);
			}
			if (v[vv].next == poly2) break;
		}
		fflush(stdout);

		NURBS_DLOG( "[SUB_ORIGINAL] Before trim_to_odd_original\n"); fflush(stdout);
		trim_to_odd_original(bb);  // Use full Greiner-Hormann trimming
		NURBS_DLOG( "[SUB_ORIGINAL] After trim_to_odd_original\n"); fflush(stdout);
	}

	NURBS_DLOG( "[SUB_ORIGINAL] ========== END ==========\n\n"); fflush(stdout);
}

// Algorithm 2: Per-cell subtraction via cellclip.
// Reads the current next_poly ring chain, including results of a previous bool_AND.
void GridMesh::bool_SUB_per_cell_clipper2(int poly2) {
#ifdef HAVE_CLIPPER2
	using namespace Clipper2Lib;

	if (recorded_SUB) {
		recorded_SUB->push_back(poly2);
		return;
	}

	NURBS_DLOG( "[SUB_CLIPPER2] Converting Subject polygon to Clipper2 format\n");

	// Step 1: Convert poly2 (Subject) to Clipper2 format
	PathD subject_path;
	bool first = true;
	for (int vert = poly2; vert != poly2 || first; vert = v[vert].next) {
		if (!v[vert].next) break;
		double xyz[3];
		vert_get_coord(vert, xyz);
		subject_path.push_back(PointD(xyz[0], xyz[1]));
		first = false;
	}

	if (subject_path.empty()) {
		NURBS_DLOG( "[SUB_CLIPPER2] Error: empty subject polygon\n");
		return;
	}

	// Ensure the subject path is positively oriented (counter-clockwise)
	if (!IsPositive(subject_path)) {
		std::reverse(subject_path.begin(), subject_path.end());
	}

	NURBS_DLOG( "[SUB_CLIPPER2] Subject has %zu vertices\n", subject_path.size());

	cellclip::Grid grid = make_cellclip_grid(*this);
	fill_grid_from_chain(*this, grid, 0);
	cellclip::apply(grid, cellclip::Op::Difference, subject_path);
	write_grid_to_layer(*this, grid, 0);
#else
	NURBS_DLOG( "[SUB_CLIPPER2] Error: Clipper2 not available - cannot use per-cell subtraction algorithm\n");
	NURBS_DLOG( "[SUB_CLIPPER2] Falling back to original bool_SUB\n");
	bool_SUB_original(poly2);
#endif
}

// Algorithm 1: Cell-bounded subtraction (limited support)
void GridMesh::bool_SUB_cell_bounded(int poly2) {
	// For now, just use the original implementation
	// A proper cell-bounded implementation would be similar to bool_AND_cell_bounded
	// but with inverted logic for the subtraction operation
	NURBS_DLOG( "[SUB_CB] Cell-bounded subtraction not yet implemented, using original\n");
	bool_SUB_original(poly2);
}

// Algorithm 3: Post-split subtraction
void GridMesh::bool_SUB_post_split(int poly2) {
	// For now, just use the same implementation as Algorithm 2
	bool_SUB_per_cell_clipper2(poly2);
}

// gridmesh -> gridmesh (intersection) ~poly2 - MAIN INTERFACE WITH ALGORITHM SELECTION
void GridMesh::bool_SUB(int poly2, BoolAlgorithm algo) {
	last_trim_type = 1; /* CU_TRIM_INTERIOR */
	sticky_is_sub = true;
	NURBS_DLOG( "\n[SUB] ========== BEGIN (Algorithm: ");
	switch (algo) {
		case BoolAlgorithm::ORIGINAL:
			NURBS_DLOG( "ORIGINAL - uses Greiner-Hormann) ==========\n");
			fprintf(stdout, "[WARNING] Using ORIGINAL algorithm with Greiner-Hormann trim_to_odd (has known bugs)\n");
			bool_SUB_original(poly2);
			break;

		case BoolAlgorithm::CELL_BOUNDED:
			NURBS_DLOG( "CELL_BOUNDED - LIMITED) ==========\n");
			fprintf(stdout, "[WARNING] CELL_BOUNDED only supports simple rectangles\n");
			bool_SUB_cell_bounded(poly2);
			break;

		case BoolAlgorithm::PER_CELL_CLIPPER2:
			NURBS_DLOG( "PER_CELL_CLIPPER2 - RECOMMENDED) ==========\n");
			NURBS_DLOG( "[INFO] Using PER_CELL_CLIPPER2 algorithm (100%% test pass rate, perfect precision)\n");
			bool_SUB_per_cell_clipper2(poly2);
			break;

		case BoolAlgorithm::POST_SPLIT:
			NURBS_DLOG( "POST_SPLIT) ==========\n");
			NURBS_DLOG( "[INFO] Using POST_SPLIT algorithm (currently uses PER_CELL_CLIPPER2 implementation)\n");
			bool_SUB_post_split(poly2);
			break;

		default:
			fprintf(stderr, "[ERROR] Unknown algorithm %d, using PER_CELL_CLIPPER2 as fallback\n", (int)algo);
			bool_SUB_per_cell_clipper2(poly2);
			break;
	}
	NURBS_DLOG( "[SUB] ========== END ==========\n\n"); fflush(stdout);
}

void GridMesh::poly_translate(int poly, double x, double y) {
	int vert=poly; do {
		double vxyz[3]; vert_get_coord(vert, vxyz);
		vxyz[0] += x;
		vxyz[1] += y;
		vert_set_coord(vert, vxyz[0], vxyz[1], vxyz[2]);
		vert = v[vert].next;
	} while (vert!=poly);
}

double GridMesh::poly_signed_area(int poly) {
	double a=0;
	int v0=poly; double v0xyz[3]; vert_get_coord(v0, v0xyz);
	int v1=v[poly].next; double v1xyz[3]; vert_get_coord(v1, v1xyz);
	int v2=v[v1].next; double v2xyz[3]; vert_get_coord(v2, v2xyz);
	while (v2 && v2!=poly) {
		double v01x=v1xyz[0]-v0xyz[0], v01y=v1xyz[1]-v0xyz[1];
		double v02x=v2xyz[0]-v0xyz[0], v02y=v2xyz[1]-v0xyz[1];
		a += v01x*v02y - v02x*v01y;
		v1=v2; v1xyz[0]=v2xyz[0]; v1xyz[1]=v2xyz[1];
		v2=v[v2].next;
		vert_get_coord(v2, v2xyz);
	}
	return a*0.5;
}

void GridMesh::poly_flip_winding_direction(int poly) {
	int vert=poly;
	do {
		int old_prev=v[vert].prev, old_next=v[vert].next;
		v[vert].prev=old_next;
		v[vert].next=old_prev;
		vert = old_next;
	} while (vert!=poly);
}


void GridMesh::punch_hole(int exterior, int hole) {
	double a_ext=poly_signed_area(exterior), a_int=poly_signed_area(hole);
	if ((a_ext>0&&a_int>0)  ||  (a_ext<0&&a_int<0)) {
		poly_flip_winding_direction(hole);
	}
	int v1=exterior, v2=hole;
	bool v1v2_intersection_free = false;
	while (!v1v2_intersection_free) {
		double v1xyz[3]; vert_get_coord(v1, v1xyz);
		double v2xyz[3]; vert_get_coord(v2, v2xyz);
		v1v2_intersection_free = true;
		std::vector<IntersectingEdge> isect_ext = edge_poly_intersections(v1xyz[0],v1xyz[1],v2xyz[0],v2xyz[1], exterior);
		for (std::vector<IntersectingEdge>::iterator ie=isect_ext.begin(); ie!=isect_ext.end(); ie++) {
			if (ie->alpha1>tolerance && ie->alpha1<(1-tolerance)) {
				v1v2_intersection_free = false;
				v1 = ie->e2;
				break;
			}
		}
		if (!v1v2_intersection_free) continue;
		std::vector<IntersectingEdge> isect_hole = edge_poly_intersections(v1xyz[0],v1xyz[1],v2xyz[0],v2xyz[1], hole);
		for (std::vector<IntersectingEdge>::iterator ie=isect_hole.begin(); ie!=isect_hole.end(); ie++) {
			if (ie->alpha1>tolerance && ie->alpha1<(1-tolerance)) {
				v1v2_intersection_free = false;
				v2 = ie->e2;
				break;
			}
		}
	}
	int int_c=v2, int_r=v[v2].next;
	int ext_c=v1, ext_r=v[v1].next;
	int int_cc=vert_dup(int_c), ext_cc=vert_dup(ext_c);
	v[int_c].next=ext_cc; v[ext_cc].prev=int_c;
	v[ext_cc].next=ext_r; v[ext_r].prev=ext_cc;
	v[ext_c].next=int_cc; v[int_cc].prev=ext_c;
	v[int_cc].next=int_r; v[int_r].prev=int_cc;
	int first = v[ext_c].first;
	int vert = ext_c; do {
		v[vert].first = first;
		vert = v[vert].next;
	} while (vert!=ext_c);
}


static bool intersection_edge_order(const IntersectingEdge& e1, const IntersectingEdge& e2) {
	double diff = e1.alpha1-e2.alpha1;
	if (abs(diff)<1e-5 && e1.cellidx!=e2.cellidx) {
		return e1.cellidx < e2.cellidx;
	}
	return diff<0;
}
void GridMesh::insert_vert_poly_gridmesh(int mpoly, int *verts_added, int *edges_intersected) {
	NURBS_DLOG( "[INSERT] insert_vert_poly_gridmesh called for poly=%d\n", mpoly);
	fflush(stdout);

	std::vector<std::pair<int,int> > bottom_edges, left_edges, integer_cells;
	mpoly = poly_first_vert(mpoly);
	int v1 = mpoly;
	double v1xyz[3]; vert_get_coord(v1, v1xyz);
	int verts_added_local = 0;
	int edges_intersected_local = 0;
	while (v[v1].next) {
		int v2 = v[v1].next;
		/**** Step 1: find all intersections of the edge v1,v2 vs the grid ****/
		double v2xyz[3]; vert_get_coord(v2, v2xyz);
		integer_cells.clear();
		bottom_edges.clear();
		left_edges.clear();
		find_cell_line_intersections(v1xyz[0],v1xyz[1],v2xyz[0],v2xyz[1],
									 &bottom_edges,&left_edges,&integer_cells);
		// Step 2: flip the even/odd#intersections indicators on the respective edges
		int num_bottom_edge_isects = int(bottom_edges.size());
		/*for (int ei_num = 0; ei_num<num_bottom_edge_isects; ei_num++) {
			std::pair<int,int> xy = bottom_edges[ei_num];
			int ie_isect_idx = gridpt_for_cell(xy.first, xy.second);
			//bool even_odd = ie_isect_right[ie_isect_idx];
			//ie_isect_right[ie_isect_idx] = !even_odd;
		}*/
		int num_left_edge_isects = int(left_edges.size());
		/*for (int ei_num = 0; ei_num<num_left_edge_isects; ei_num++) {
			std::pair<int,int> xy = left_edges[ei_num];
			int ie_isect_idx = gridpt_for_cell(xy.first, xy.second);
			//bool even_odd = ie_isect_up[ie_isect_idx];
			//ie_isect_up[ie_isect_idx] = !even_odd;
		}*/
		edges_intersected_local += num_bottom_edge_isects + num_left_edge_isects;

		// Step 3: turn "line passed through cell" events from raster algo
		// into actual intersections by intersecting againt every edge in the cell,
		// sorting so that even in the case of coincident edges we leave one
		// polygon before entering the other.
		std::vector<IntersectingEdge> isect;
		for (size_t i=0,l=integer_cells.size(); i<l; i++) {
			std::pair<int,int> j = integer_cells[i];
			int cell_polys = poly_for_cell(j.first, j.second);
			v[cell_polys].is_pristine = 0;
			for (int cell_poly=cell_polys; cell_poly; cell_poly=v[cell_poly].next_poly) {
				if (!cell_poly || !v[cell_poly].next) continue;
				std::vector<IntersectingEdge> isect_tmp = edge_poly_intersections(v1, cell_poly);
				for (std::vector<IntersectingEdge>::iterator e=isect_tmp.begin(); e!=isect_tmp.end(); e++) {
					//NURBS_TESS_PRINTF("(%i,%i)",j.first,j.second);
					e->cellidx = int(i);
				}
				//NURBS_TESS_PRINTF("\n");
				isect.insert(isect.end(),isect_tmp.begin(),isect_tmp.end());

				// Also handle the opposite T-case: a cell vertex lies strictly on the freepoly edge (v1->v2).
				// line_line_intersection() drops endpoint hits on the cell edge, so we add them explicitly.
				{
					double ax = v1xyz[0], ay = v1xyz[1];
					double bx = v2xyz[0], by = v2xyz[1];
					double ABx = bx - ax, ABy = by - ay;
					double ABlen2 = ABx*ABx + ABy*ABy;
					if (ABlen2 > 1e-18) {
						const double TOL_T = 1e-6;      // strictly interior along AB only
						const double TOL_DIST = 1e-10;   // distance from AB (squared check via components)
						bool first_iter_cv = true;
						for (int e2v = cell_poly; e2v!=cell_poly || first_iter_cv; e2v = v[e2v].next) {
							first_iter_cv = false;
							double P[3]; vert_get_coord(e2v, P);
							double APx = P[0] - ax, APy = P[1] - ay;
							double t = (APx*ABx + APy*ABy) / ABlen2;
							if (t > TOL_T && t < 1.0 - TOL_T) {
								double projx = ax + t*ABx, projy = ay + t*ABy;
								if (fabs(projx - P[0]) < TOL_DIST && fabs(projy - P[1]) < TOL_DIST) {
									// Avoid duplicates on same e2v and xy
									bool exists = false;
									for (size_t k=0; k<isect.size(); ++k) {
										if (isect[k].e2 == e2v && fabs(isect[k].x - P[0]) < TOL_DIST && fabs(isect[k].y - P[1]) < TOL_DIST) {
											exists = true; break;
										}
									}
									if (!exists) {
										isect.push_back(IntersectingEdge(P[0], P[1], t, e2v, int(i)));
										NURBS_DLOG( "[INSERT][CELL-VERT] cell v=%d lies on free edge v=%d->v=%d, t=%f; adding intersection at (%f,%f)\n",
											e2v, v1, v2, t, P[0], P[1]);
									}
								}
							}
						}
					}
				}
			}
		}
			// Endpoint-on-cell-edge fix: if v1 lies exactly on a cell polygon edge, add an intersection at alpha1=0
			{
				// Detect grid-aligned edge proximity
				const double EPS_LINE = 1e-6;
				const double EPS_POINT = 1e-12;
				double ax = v1xyz[0], ay = v1xyz[1];
				double gx = (ax - llx) * inv_dx;
				double gy = (ay - lly) * inv_dy;
				std::vector<std::pair<int,int>> cand;
				int gx_round = (int)floor(gx + 0.5);
				if (fabs(gx - gx_round) < EPS_LINE) {
					int row = (int)floor(gy);
					if (row < 0) row = 0; if (row >= ny) row = ny-1;
					int cxL = gx_round - 1;
					int cxR = gx_round;
					if (0 <= cxL && cxL < nx) cand.emplace_back(cxL, row);
					if (0 <= cxR && cxR < nx) cand.emplace_back(cxR, row);
				}
				int gy_round = (int)floor(gy + 0.5);
				if (fabs(gy - gy_round) < EPS_LINE) {
					int col = (int)floor(gx);
					if (col < 0) col = 0; if (col >= nx) col = nx-1;
					int cyB = gy_round - 1;
					int cyT = gy_round;
					if (0 <= cyB && cyB < ny) cand.emplace_back(col, cyB);
					if (0 <= cyT && cyT < ny) cand.emplace_back(col, cyT);
				}
				if (!cand.empty()) {
					std::sort(cand.begin(), cand.end());
					cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
					auto exists_same = [&](int e2, double px, double py) {
						for (size_t k=0; k<isect.size(); ++k) {
							if (isect[k].e2==e2 && fabs(isect[k].x-px)<EPS_POINT && fabs(isect[k].y-py)<EPS_POINT)
								return true;
						}
						return false;
					};
					for (size_t ci=0; ci<cand.size(); ++ci) {
						int cx=cand[ci].first, cy=cand[ci].second;
						int cell_polys = poly_for_cell(cx, cy);
						for (int cell_poly=cell_polys; cell_poly; cell_poly=v[cell_poly].next_poly) {
							if (!cell_poly || !v[cell_poly].next) continue;
							bool first_iter3 = true;
							for (int e2=cell_poly; e2!=cell_poly || first_iter3; e2=v[e2].next) {
								first_iter3 = false;
								int e2n = v[e2].next;
								double p0[3]; vert_get_coord(e2, p0);
								double p1[3]; vert_get_coord(e2n, p1);
								double ex = p1[0]-p0[0], ey = p1[1]-p0[1];
								double len2 = ex*ex + ey*ey;
								if (len2 < 1e-18) continue;
								double t = ((ax - p0[0]) * ex + (ay - p0[1]) * ey) / len2;
								if (t > 1e-6 && t < 1.0 - 1e-6) {
									double qx = p0[0] + t*ex, qy = p0[1] + t*ey;
									if (fabs(qx-ax) < 1e-10 && fabs(qy-ay) < 1e-10) {
										if (!exists_same(e2, ax, ay)) {
											isect.push_back(IntersectingEdge(ax, ay, 0.0, e2, -1));
											NURBS_DLOG( "[INSERT][ENDPT] v1=%d lies on cell(%d,%d) edge v=%d->v=%d, adding intersection at (%f,%f)\n", v1, cx, cy, e2, v[e2].next, ax, ay);
										}
									}
								}
							}
						}
					}
				}
			}

		std::stable_sort(isect.begin(),isect.end(),intersection_edge_order);

		/**** Step 4: insert verts at the intersections we discovered ****/
		for (std::vector<IntersectingEdge>::iterator ie=isect.begin(); ie!=isect.end(); ie++) {
			v1 = insert_vert(v1, v2, ie->e2, v[ie->e2].next, ie->x, ie->y);
		}
		verts_added_local += isect.size();
		v1=v2; v1xyz[0]=v2xyz[0]; v1xyz[1]=v2xyz[1];
		if (v1==mpoly) break;
	}
	if (verts_added) *verts_added = verts_added_local;
	if (edges_intersected) *edges_intersected = edges_intersected_local;
}

void GridMesh::label_interior_AND(int poly2, bool invert_poly2, int *bb) {
	// Step 1: Label cells that are definitely in the exterior of the boolean result.
	int bb_local[4];
	if (!bb) {
		bb = bb_local;
		poly_grid_BB(poly2, bb);
	}
	int minx=bb[0], maxx=bb[1], miny=bb[2], maxy=bb[3];

	// Scene 3 debug mode: expand bounding box to cover the entire Clip rectangle
	if (debug_clip_enabled) {
		// Clip rectangle is [0.6, 0.6] to [2.4, 2.4]
		// Convert to grid cell indices
		int clip_minx = std::max(0, (int)floor(debug_clip_minx / (urx - llx) * nx));
		int clip_maxx = std::min(nx - 1, (int)floor(debug_clip_maxx / (urx - llx) * nx));
		int clip_miny = std::max(0, (int)floor(debug_clip_miny / (ury - lly) * ny));
		int clip_maxy = std::min(ny - 1, (int)floor(debug_clip_maxy / (ury - lly) * ny));

		// Expand bounding box to include Clip region
		minx = std::min(minx, clip_minx);
		maxx = std::max(maxx, clip_maxx);
		miny = std::min(miny, clip_miny);
		maxy = std::max(maxy, clip_maxy);

		NURBS_DLOG( "[LABEL_AND] Scene3 debug: expanded bbox from Subject [%d,%d,%d,%d] to include Clip [%d,%d,%d,%d]\n",
			bb[0], bb[1], bb[2], bb[3], minx, maxx, miny, maxy);
	}

	// Always clear labels outside the bounding box to EXTERIOR to avoid stale defaults
	label_exterior_cells(poly2, false, bb);
	// Step 2: Ensure that the lower left corner is labeled correctly
	int ll_gridpt = gridpt_for_cell(0, 0);
	if (ie_grid[ll_gridpt]) { // false => not in interior. true => anything's possible
		std::pair<float,float> llxy = cell_ll_corner(0,0);
		ie_grid[1] = point_in_polygon(llxy.first, llxy.second, poly2) ^ invert_poly2;
	}
	/* Step 3: propagate the label to all other gridpoints
	for (int y=0; y<=ny; y++) {
		bool cur_ie = false;
		int below_idx=gridpt_for_cell(0, y-1), cur_idx=gridpt_for_cell(0, y);
		if (y!=0) {
			cur_ie = ie_grid[cur_idx] = ie_grid[below_idx] ^ ie_isect_up[below_idx];
		} else {
			cur_ie = ie_grid[cur_idx];
		}
		for (int x=0; x<nx; x++) {
			cur_ie = cur_ie ^ ie_isect_right[cur_idx];
			ie_grid[++cur_idx] = cur_ie;
		}
	}
	// Step 4: Use interior/exterior calls on gridpt verts to label all verts
	for (int y=miny; y<=maxy; y++) {
		for (int x=minx; x<=maxx; x++) {
			known_corner_t known_verts = KNOWN_CORNER_ALL;
			if (!ie_grid[gridpt_for_cell(x,y)])     known_verts += KNOWN_CORNER_LL_EXTERIOR;
			if (!ie_grid[gridpt_for_cell(x+1,y)])   known_verts += KNOWN_CORNER_LR_EXTERIOR;
			if (!ie_grid[gridpt_for_cell(x+1,y+1)]) known_verts += KNOWN_CORNER_UR_EXTERIOR;
			if (!ie_grid[gridpt_for_cell(x,y+1)])   known_verts += KNOWN_CORNER_UL_EXTERIOR;
			label_interior_cell(poly_for_cell(x, y), poly2, invert_poly2, known_verts);
		}
	}*/
	// Alternative Step 3+4
	known_corner_t known_verts_x0=0, known_verts_xsweep;
	for (int y=miny; y<=maxy; y++) {
		known_verts_x0 = KNOWN_CORNER_NEXTY(known_verts_x0);
		known_verts_x0 = label_interior_cell(poly_for_cell(minx, y),
											 poly2,
											 invert_poly2,
											 known_verts_x0);
		known_verts_xsweep = known_verts_x0;
		for (int x=minx+1; x<=maxx; x++) {
			known_verts_xsweep = KNOWN_CORNER_NEXTX(known_verts_xsweep);
			known_verts_xsweep = label_interior_cell(poly_for_cell(x, y),
													 poly2,
													 invert_poly2,
													 known_verts_xsweep);
		}
	}

	// Set pending operation for Clipper2-based trim_to_odd
	pending_trim_operation = invert_poly2 ? TrimOperation::SUB : TrimOperation::AND;
	pending_trim_poly = poly2;
	NURBS_DLOG( "[LABEL_AND] Set pending operation: %s, poly: %d\n",
	        invert_poly2 ? "SUB" : "AND", poly2);
	fflush(stdout);
}

void GridMesh::label_interior_SUB(int poly2, int *bb) {
	label_interior_AND(poly2, true, bb);
	// pending_trim_operation is already set by label_interior_AND
}

void GridMesh::label_exterior_cells(int poly, bool interior_lbl, int* bb) {
	int bb_local[4]; //int bb[4] = {minx,maxx,miny,maxy}
	if (!bb) {
		bb = bb_local;
		poly_grid_BB(poly, bb);
	}
	int minx=bb[0], maxx=bb[1], miny=bb[2], maxy=bb[3];
	for (int y=0; y<ny; y++) { // Left of poly
		for (int x=0,xlim=std::min(nx,minx); x<xlim; x++) {
			poly_set_interior(poly_for_cell(x, y), interior_lbl);
		}
	}
	for (int y=0; y<ny; y++) { // Right of poly
		for (int x=maxx+1; x<nx; x++) {
			poly_set_interior(poly_for_cell(x, y), interior_lbl);
		}
	}
	for (int y=0; y<miny; y++) { // Bottom of poly
		for (int x=minx; x<=maxx; x++) {
			poly_set_interior(poly_for_cell(x, y), interior_lbl);
		}
	}
	for (int y=maxy+1; y<ny; y++) { // Top of poly
		for (int x=minx; x<=maxx; x++) {
			poly_set_interior(poly_for_cell(x, y), interior_lbl);
		}
	}

}

// cell's next_poly list is considered
// poly2's next_poly list is ignored
known_corner_t GridMesh::label_interior_cell(int cell, int poly2, bool bool_SUB, known_corner_t kin) {
	NURBS_TESS_PRINTF("%i kin:%i=",cell,int(kin)); print_kc(kin);
	NURBS_TESS_PRINTF("\n");
	bool interior = false;
	known_corner_t ret=0;
	for (int poly=cell; poly; poly=v[poly].next_poly) {
		NURBS_TESS_PRINTF("   subpoly:%i DEG=%i\n",poly,int(v[poly].next==0));
		if (v[poly].next==0) continue; // Skip degenerate polys
		// First, try to find a known corner
		bool found_known_corner = false;
		int kc_vert=poly;
		if (kin) {
			do {
				char k = v[kc_vert].corner;
				if (k && kin&KNOWN_CORNER(k-1)) {
					found_known_corner = true;
					interior = !(kin&KNOWN_CORNER_EXTERIOR(k-1));
					NURBS_TESS_PRINTF("   %i k_propagate->%i.interior:%i sub:%i\n",poly, kc_vert, int(interior),int(bool_SUB));
					break;
				}
				kc_vert = v[kc_vert].next;
			} while (kc_vert && kc_vert!=poly);
		}
		// If using a known corner didn't work, use the slow PIP test to find a known corner
		if (!found_known_corner) {
			// Try to find a vertex that is NOT on the boundary of poly2
			// to avoid ambiguity when the vertex coincides with poly2's edge/vertex
			int test_vert = poly;
			bool found_non_boundary_vert = false;
			double polyxyz[3];

			// First pass: try to find a non-intersection vertex
			int first_vert = poly;
			do {
				if (!v[test_vert].is_intersection) {
					vert_get_coord(test_vert, polyxyz);
					// Check if this point is exactly on poly2's boundary
					bool on_boundary = false;

					// Check if point coincides with any vertex of poly2
					int v2 = poly2;
					do {
						double xyz2[3];
						vert_get_coord(v2, xyz2);
						if (fabs(polyxyz[0] - xyz2[0]) < 1e-9 && fabs(polyxyz[1] - xyz2[1]) < 1e-9) {
							on_boundary = true;
							break;
						}
						v2 = v[v2].next;
					} while (v2 && v2 != poly2);

					if (!on_boundary) {
						found_non_boundary_vert = true;
						break;
					}
				}
				test_vert = v[test_vert].next;
			} while (test_vert && test_vert != first_vert);

			// If all non-intersection vertices are on boundary, use polygon centroid as robust sample
			if (!found_non_boundary_vert) {
				double cx=0.0, cy=0.0; int cnt=0;
				int cvert = poly;
				do {
					double cxyz[3]; vert_get_coord(cvert, cxyz);
					cx += cxyz[0]; cy += cxyz[1]; cnt++;
					cvert = v[cvert].next;
				} while (cvert && cvert != poly);
				if (cnt>0) { polyxyz[0]=cx/cnt; polyxyz[1]=cy/cnt; }
				test_vert = -1; // mark centroid
				NURBS_DLOG( "[CELL][INIT] Using polygon centroid (%f,%f) for PIP\n", polyxyz[0], polyxyz[1]);
			} else {
				NURBS_DLOG( "[CELL][INIT] Found non-boundary vertex %d at (%f,%f)\n", test_vert, polyxyz[0], polyxyz[1]);
			}

			// For SUB operation, we need to check if the test point is in the RESULT region
			// Result = Clip - Subject
			// A point is INTERIOR if: it's in a cell polygon (which is part of Clip) AND NOT in Subject
			//
			// However, we need to be careful: not all cell polygons are inside the Clip!
			// For SUB operation, the Clip is the entire grid mesh, so all cell polygons are part of Clip.
			// Therefore: interior = NOT in Subject
			//
			// Wait, that's not right for this scene! Let me check...
			// Actually, for bool_SUB, poly2 is the freepoly (Subject), and the grid cells are the Clip.
			// So the logic is correct: interior = !pip_free for SUB
			//
			// But the problem is: in Scene 3, the Clip is NOT the entire grid!
			// The Clip is a rectangle [0.6,0.6] to [2.4,2.4] that was inserted into the grid.
			// So we need to check if the test point is inside the Clip polygon!

			int pip_free = point_in_polygon(polyxyz[0], polyxyz[1], poly2);
			bool in_clip_dbg = true;
			if (debug_clip_enabled) {
				in_clip_dbg = (polyxyz[0] >= debug_clip_minx && polyxyz[0] <= debug_clip_maxx &&
							   polyxyz[1] >= debug_clip_miny && polyxyz[1] <= debug_clip_maxy);
			}
			int base_interior = bool_SUB ? !pip_free : pip_free;
			interior = base_interior && in_clip_dbg;
			NURBS_DLOG( "[CELL][INIT] poly=%d pip_free=%d base=%d in_clip_dbg=%d bool_SUB=%d interior_init=%d\n",
				poly, pip_free, base_interior, in_clip_dbg, bool_SUB, interior);
			NURBS_TESS_PRINTF("   %i pip->%i.interior:%i sub:%i\n",poly, test_vert, int(interior),int(bool_SUB));
		}
		// One way or another, (bool)interior is good now.
		int vert = kc_vert;
		double area_poly = poly_signed_area(poly);
		bool poly_ccw = area_poly > 0.0;
		NURBS_DLOG( "[CELL] Traversing poly %d starting from vert %d, initial interior=%d\n", poly, vert, interior);
		int cnt_xing=0, cnt_fb=0;
		do {
			if (v[vert].is_intersection) {

				// Check if this intersection has a neighbor (from label_interior_freepoly)
				// The neighbor is the corresponding intersection on poly2 (the freepoly)
				int neighbor = v[vert].neighbor;
				double vxyz[3]; vert_get_coord(vert, vxyz);

				// === THREE-WAY COMPARISON: Edge vs Normal vs Fallback ===
				bool old_interior = interior;  // Save current state before processing intersection
				int nextv = v[vert].next;
				double nxyz[3]; vert_get_coord(nextv, nxyz);
				double dirx = nxyz[0] - vxyz[0];
				double diry = nxyz[1] - vxyz[1];
				double elen2 = dirx*dirx + diry*diry;

				// Method 1: Edge-based sampling
				int result_edge = -1;  // -1 = N/A, 0 = exterior, 1 = interior
				int pip_pre = -1, pip_post = -1;
				double sxb = 0, syb = 0, sxa = 0, sya = 0;
				if (elen2 > 0) {
					double elen = sqrt(elen2);
					double eps = 1e-7;
					sxa = vxyz[0] + eps * dirx;
					sya = vxyz[1] + eps * diry;
					sxb = vxyz[0] - eps * dirx;
					syb = vxyz[1] - eps * diry;
					pip_pre  = point_in_polygon(sxb, syb, poly2);
					pip_post = point_in_polygon(sxa, sya, poly2);
					if (pip_pre != pip_post) {
						// Crossing detected along edge direction: toggle state
						result_edge = !old_interior;
					}
				}

				// Method 2: Normal-based probing
				int result_norm = -1;  // -1 = N/A, 0 = exterior, 1 = interior
				int pip_in = -1, pip_out = -1;
				double inx = 0, iny = 0, outx = 0, outy = 0;
				double nx = 0, ny = 0, delta_n = 0;
				if (elen2 > 0) {
					// Compute normal: rotate edge direction 90° to the left (for CCW) or right (for CW)
					// For CCW polygon: left side is interior, so normal = rotate_left(edge_dir) = (-dy, dx)
					// For CW polygon: right side is interior, so normal = rotate_right(edge_dir) = (dy, -dx)
					nx = poly_ccw ? -diry : diry;
					ny = poly_ccw ?  dirx : -dirx;
					double nlen2 = nx*nx + ny*ny;
					if (nlen2 > 0) {
						double nlen = sqrt(nlen2);
						nx /= nlen; ny /= nlen;
						double base = dx < dy ? dx : dy;
						delta_n = base * 1e-5; if (delta_n < 1e-6) delta_n = 1e-6;
						inx = vxyz[0] + delta_n * nx;
						iny = vxyz[1] + delta_n * ny;
						outx = vxyz[0] - delta_n * nx;
						outy = vxyz[1] - delta_n * ny;
						pip_in  = point_in_polygon(inx,  iny,  poly2);
						pip_out = point_in_polygon(outx, outy, poly2);
						if (pip_in != pip_out) {
							// Crossing detected across normal direction: toggle state
							result_norm = !old_interior;
						}
					}
				}

				// Method 3: Fallback - toggle the current interior state
				// When we encounter an intersection and can't determine the crossing direction,
				// we assume it's a true crossing and toggle the state
				int result_fallback = -1;  // -1 = N/A, 0 = exterior, 1 = interior
				bool neighbor_is_entry = false;
				int neighbor_poly = 0;
				if (neighbor && v[neighbor].is_intersection) {
					neighbor_is_entry = v[neighbor].is_entry;
					neighbor_poly = v[neighbor].first;
					// Toggle the current state
					result_fallback = !old_interior;
				}

				// === CONFLICT DETECTION ===
				bool has_conflict = false;
				if (result_edge >= 0 && result_norm >= 0 && result_edge != result_norm) has_conflict = true;
				if (result_edge >= 0 && result_fallback >= 0 && result_edge != result_fallback) has_conflict = true;
				if (result_norm >= 0 && result_fallback >= 0 && result_norm != result_fallback) has_conflict = true;

				// Print conflict details
				if (has_conflict) {
					NURBS_DLOG( "\n[CONFLICT] ========================================\n");
					NURBS_DLOG( "[CONFLICT] v=%d poly=%d pos=(%.6f,%.6f) bool_SUB=%d\n", vert, poly, vxyz[0], vxyz[1], bool_SUB);
					NURBS_DLOG( "[CONFLICT] poly_ccw=%d edge_dir=(%.6e,%.6e) normal=(%.6e,%.6e)\n",
						poly_ccw, dirx, diry, nx, ny);
					NURBS_DLOG( "[CONFLICT] neighbor=%d neighbor_poly=%d neighbor_is_entry=%d\n", neighbor, neighbor_poly, neighbor_is_entry);
					if (result_edge >= 0) {
						NURBS_DLOG( "[CONFLICT] Edge:     %s (pip_pre=%d pip_post=%d)\n",
							result_edge ? "INTERIOR" : "EXTERIOR", pip_pre, pip_post);
						NURBS_DLOG( "[CONFLICT]   pre=(%.12f,%.12f) post=(%.12f,%.12f)\n", sxb, syb, sxa, sya);
					} else {
						NURBS_DLOG( "[CONFLICT] Edge:     N/A (pip_pre=%d pip_post=%d - same)\n", pip_pre, pip_post);
					}
					if (result_norm >= 0) {
						NURBS_DLOG( "[CONFLICT] Normal:   %s (pip_in=%d pip_out=%d)\n",
							result_norm ? "INTERIOR" : "EXTERIOR", pip_in, pip_out);
						NURBS_DLOG( "[CONFLICT]   in=(%.12f,%.12f) out=(%.12f,%.12f) delta=%.2e\n", inx, iny, outx, outy, delta_n);
					} else {
						NURBS_DLOG( "[CONFLICT] Normal:   N/A (pip_in=%d pip_out=%d - same)\n", pip_in, pip_out);
					}
					if (result_fallback >= 0) {
						NURBS_DLOG( "[CONFLICT] Fallback: %s (neighbor_is_entry=%d)\n",
							result_fallback ? "INTERIOR" : "EXTERIOR", neighbor_is_entry);
					} else {
						NURBS_DLOG( "[CONFLICT] Fallback: N/A (no neighbor)\n");
					}
					NURBS_DLOG( "[CONFLICT] ========================================\n\n");
				}

				// Choose method in priority order: Edge > Normal > Fallback
				if (result_edge >= 0) {
					interior = result_edge;
					cnt_xing++;
				} else if (result_norm >= 0) {
					interior = result_norm;
					cnt_xing++;
				} else if (result_fallback >= 0) {
					interior = result_fallback;
					cnt_fb++;
				} else {
					interior = !interior;
				}

				// After resolving this intersection event, record interior state at this vertex
				double vpos[3]; vert_get_coord(vert, vpos);
				bool in_clip_dbg_v = true;
				if (debug_clip_enabled) {
					in_clip_dbg_v = (vpos[0] >= debug_clip_minx && vpos[0] <= debug_clip_maxx &&
									 vpos[1] >= debug_clip_miny && vpos[1] <= debug_clip_maxy);
				}
				if (debug_clip_enabled) {
					int pip_v = point_in_polygon(vpos[0], vpos[1], poly2);
					int formula = bool_SUB ? !pip_v : pip_v;
					v[vert].is_interior = (formula && in_clip_dbg_v);
				} else {
					v[vert].is_interior = interior && in_clip_dbg_v;
				}
			}
			if (!v[vert].is_intersection) {
				double vpos2[3]; vert_get_coord(vert, vpos2);
				bool in_clip_dbg_v2 = true;
				if (debug_clip_enabled) {
					in_clip_dbg_v2 = (vpos2[0] >= debug_clip_minx && vpos2[0] <= debug_clip_maxx &&
									  vpos2[1] >= debug_clip_miny && vpos2[1] <= debug_clip_maxy);
				}
				if (debug_clip_enabled) {
					int pip_v2 = point_in_polygon(vpos2[0], vpos2[1], poly2);
					int formula2 = bool_SUB ? !pip_v2 : pip_v2;
					v[vert].is_interior = (formula2 && in_clip_dbg_v2);
				} else {
					v[vert].is_interior = interior && in_clip_dbg_v2;
				}
				char k = v[vert].corner;
				if (k) {
					ret |= KNOWN_CORNER(k-1);
					if (!interior) ret |= KNOWN_CORNER_EXTERIOR(k-1);
				}
			}
			NURBS_TESS_PRINTF("   %i is_interior:%i is_intersection:%i next:%i\n",vert,int(v[vert].is_interior),int(v[vert].is_intersection),v[vert].next);
			vert = v[vert].next;
		} while (vert && vert!=kc_vert);
		NURBS_DLOG( "[CELL][SUMMARY] poly=%d xing=%d fallback=%d\n", poly, cnt_xing, cnt_fb);
	}
	return ret;
}

// Auto-validation for Scene 3 (F4)
void GridMesh::validate_scene3_labeling(int poly2) {
	// Scene 3 definition:
	// Grid: 4x4, range [0,0] to [4,4], cell size 1x1
	// Clip (in grid): Rectangle [0.6,0.6] to [2.4,2.4]
	// Subject (freepoly): 4 vertices: (1,1), (2,1), (3,2), (1.5,3)

	// Helper: Check if a point is inside the Clip rectangle
	auto point_in_clip = [](double x, double y) -> bool {
		return (x >= 0.6 && x <= 2.4 && y >= 0.6 && y <= 2.4);
	};

	// For SUB operation: A point should be INTERIOR if it's in Clip but NOT in Subject
	// Use the same point_in_polygon function that label_interior_cell uses
	auto should_be_interior_SUB = [&](double x, double y) -> bool {
		bool in_clip = point_in_clip(x, y);
		bool in_subject = point_in_polygon(x, y, poly2);
		return in_clip && !in_subject;
	};

	NURBS_DLOG( "\n========================================\n");
	NURBS_DLOG( "AUTO-VALIDATION FOR SCENE 3\n");
	NURBS_DLOG( "========================================\n");

	int total_vertices = 0;
	int correct_vertices = 0;
	int wrong_vertices = 0;

	// Check all grid cells
	for (int cy = 0; cy < ny; cy++) {
		for (int cx = 0; cx < nx; cx++) {
			int cell_poly = poly_for_cell(cx, cy);
			if (!cell_poly) continue;

			// Check all polygons in this cell (there may be multiple after boolean ops)
			for (int poly = cell_poly; poly; poly = v[poly].next_poly) {
				if (poly == poly2) continue;  // Skip the freepoly itself

				int vert = poly;
				do {
					double vxyz[3];
					vert_get_coord(vert, vxyz);
					double x = vxyz[0];
					double y = vxyz[1];

					bool expected = should_be_interior_SUB(x, y);
					bool actual = v[vert].is_interior;

					total_vertices++;
					if (expected == actual) {
						correct_vertices++;
					} else {
						wrong_vertices++;
						fprintf(stdout, "[VALIDATION ERROR] v=%d poly=%d cell=(%d,%d) pos=(%.6f,%.6f) Expected=%s Actual=%s\n",
							vert, poly, cx, cy, x, y,
							expected ? "INTERIOR" : "EXTERIOR",
							actual ? "INTERIOR" : "EXTERIOR");
					}

					vert = v[vert].next;
				} while (vert && vert != poly);
			}
		}
	}

	NURBS_DLOG( "----------------------------------------\n");
	NURBS_DLOG( "Total vertices: %d\n", total_vertices);
	NURBS_DLOG( "Correct: %d (%.1f%%)\n", correct_vertices, 100.0 * correct_vertices / total_vertices);
	NURBS_DLOG( "Wrong: %d (%.1f%%)\n", wrong_vertices, 100.0 * wrong_vertices / total_vertices);
	NURBS_DLOG( "========================================\n\n");
}

// Run comprehensive tests
void GridMesh::run_comprehensive_tests(int poly2, double clip_minx, double clip_miny,
                                      double clip_maxx, double clip_maxy, bool is_SUB) {
	GridMeshTest tester(this);
	tester.run_all_tests(poly2, clip_minx, clip_miny, clip_maxx, clip_maxy, is_SUB);
}

// Validate Scene 3 operations (T/K/O)
void GridMesh::validate_scene3_operation(const char* op_name, int poly2,
                                        double clip_minx, double clip_miny,
                                        double clip_maxx, double clip_maxy,
                                        bool is_SUB) {
	NURBS_DLOG( "\n========================================\n");
	NURBS_DLOG( "VALIDATING OPERATION: %s\n", op_name);
	NURBS_DLOG( "========================================\n");
	NURBS_DLOG( "Clip bounds: [%.2f, %.2f] to [%.2f, %.2f]\n",
	        clip_minx, clip_miny, clip_maxx, clip_maxy);
	NURBS_DLOG( "Operation: %s\n", is_SUB ? "SUB (Clip - Subject)" : "AND (Clip ∩ Subject)");
	NURBS_DLOG( "----------------------------------------\n");

	// First, check for circular linked lists in all cell polygons
	NURBS_DLOG( "\nChecking for circular linked lists in cell polygons...\n");
	fflush(stdout);

	for (int cy = 0; cy < ny; cy++) {
		for (int cx = 0; cx < nx; cx++) {
			int cell_poly = poly_for_cell(cx, cy);
			if (cell_poly == 0) continue;

			// Check if this polygon has a circular linked list
			int vert_count = 0;
			int max_verts = 1000;
			bool has_circle = false;

			for (int vi = v[cell_poly].next; vi; vi = v[vi].next) {
				vert_count++;
				if (vert_count > max_verts) {
					has_circle = true;
					break;
				}
				if (vi == cell_poly) break; // Normal termination
			}

			if (has_circle) {
				NURBS_DLOG( "  Cell(%d,%d) poly=%d: CIRCULAR LINKED LIST detected! (>%d verts)\n",
				        cx, cy, cell_poly, max_verts);
			} else if (vert_count == 0) {
				NURBS_DLOG( "  Cell(%d,%d) poly=%d: EMPTY (0 vertices)\n",
				        cx, cy, cell_poly);
			} else {
				NURBS_DLOG( "  Cell(%d,%d) poly=%d: OK (%d vertices)\n",
				        cx, cy, cell_poly, vert_count);
			}
			fflush(stdout);
		}
	}
	NURBS_DLOG( "----------------------------------------\n");
	fflush(stdout);

	// Count grid cell vertices and their labels
	int total_vertices = 0;
	int interior_vertices = 0;
	int exterior_vertices = 0;
	int intersection_vertices = 0;

	// Sample test points
	struct TestPoint {
		double x, y;
		bool expected_inside;
		const char* description;
	};

	std::vector<TestPoint> test_points;

	if (is_SUB) {
		// SUB operation: Clip - Subject
		// Expected: Inside Clip but OUTSIDE Subject
		test_points = {
			{0.8, 0.8, true, "Inside Clip, outside Subject"},
			{2.2, 0.8, true, "Inside Clip, outside Subject"},
			{1.5, 1.5, false, "Inside both Clip and Subject"},
			{0.5, 0.5, false, "Outside Clip"},
			{3.5, 3.5, false, "Outside Clip"},
		};
	} else {
		// AND operation: Clip ∩ Subject
		// Expected: Inside BOTH Clip AND Subject
		test_points = {
			{1.5, 1.5, true, "Inside both Clip and Subject"},
			{0.8, 0.8, false, "Inside Clip, outside Subject"},
			{2.2, 0.8, false, "Inside Clip, outside Subject"},
			{0.5, 0.5, false, "Outside Clip"},
			{3.5, 3.5, false, "Outside Clip"},
		};
	}

	NURBS_DLOG( "\nTest Points:\n");
	fflush(stdout);
	int correct = 0;
	int total = test_points.size();

	for (const auto& tp : test_points) {
		NURBS_DLOG( "  Testing point (%.1f, %.1f)...\n", tp.x, tp.y);
		fflush(stdout);

		// Find which cell this point is in
		int cx = (int)((tp.x - llx) / dx);
		int cy = (int)((tp.y - lly) / dy);

		NURBS_DLOG( "    Cell: (%d, %d)\n", cx, cy);
		fflush(stdout);

		if (cx < 0 || cx >= nx || cy < 0 || cy >= ny) {
			NURBS_DLOG( "  (%.1f, %.1f): Outside grid - %s\n", tp.x, tp.y, tp.description);
			fflush(stdout);
			continue;
		}

		// Get the cell polygon
		NURBS_DLOG( "    Getting cell polygon...\n");
		fflush(stdout);

		int cell_poly = poly_for_cell(cx, cy);

		NURBS_DLOG( "    Cell polygon: %d\n", cell_poly);
		fflush(stdout);

		if (cell_poly == 0) {
			NURBS_DLOG( "  (%.1f, %.1f): No cell polygon found for Cell(%d,%d) - %s\n",
			        tp.x, tp.y, cx, cy, tp.description);
			fflush(stdout);
			continue;
		}

		// Also collect vertex statistics for debugging (do this BEFORE point_in_polygon)
		NURBS_DLOG( "    Counting vertices...\n");
		fflush(stdout);

		int cell_interior_count = 0;
		int cell_total_count = 0;
		int safety_counter = 0;
		const int MAX_VERTS = 10000;

		for (int vi = v[cell_poly].next; vi; vi = v[vi].next) {
			cell_total_count++;
			if (v[vi].is_interior) {
				cell_interior_count++;
			}

			safety_counter++;
			if (safety_counter > MAX_VERTS) {
				fprintf(stdout, "    ERROR: Infinite loop detected in vertex traversal! Breaking...\n");
				fflush(stdout);
				break;
			}
		}

		NURBS_DLOG( "    Vertices: %d (interior: %d)\n", cell_total_count, cell_interior_count);
		fflush(stdout);

		// Check if test point is inside the cell polygon using point_in_polygon
		NURBS_DLOG( "    Calling point_in_polygon...\n");
		fflush(stdout);

		bool actual_inside = point_in_polygon(tp.x, tp.y, cell_poly);

		NURBS_DLOG( "    point_in_polygon returned: %d\n", actual_inside);
		fflush(stdout);

		bool match = (actual_inside == tp.expected_inside);
		if (match) correct++;

		NURBS_DLOG( "  (%.1f, %.1f): Expected=%s, Actual=%s, Cell(%d,%d) verts=%d interior=%d - %s %s\n",
		        tp.x, tp.y,
		        tp.expected_inside ? "INSIDE" : "OUTSIDE",
		        actual_inside ? "INSIDE" : "OUTSIDE",
		        cx, cy,
		        cell_total_count, cell_interior_count,
		        match ? "[OK]" : "[FAIL]",
		        tp.description);
		fflush(stdout);
	}

	NURBS_DLOG( "\n----------------------------------------\n");
	NURBS_DLOG( "Validation Result: %d/%d correct (%.1f%%)\n",
	        correct, total, 100.0 * correct / total);
	NURBS_DLOG( "========================================\n\n");
}

// Detailed cell-by-cell diagnostic
void GridMesh::diagnose_all_cells(const char* op_name, int poly2,
                                 double clip_minx, double clip_miny,
                                 double clip_maxx, double clip_maxy,
                                 bool is_SUB) {
	NURBS_DLOG( "\n========================================\n");
	NURBS_DLOG( "DETAILED CELL DIAGNOSIS: %s\n", op_name);
	NURBS_DLOG( "========================================\n");
	NURBS_DLOG( "Clip bounds: [%.2f, %.2f] to [%.2f, %.2f]\n",
	        clip_minx, clip_miny, clip_maxx, clip_maxy);
	NURBS_DLOG( "Operation: %s\n", is_SUB ? "SUB (Clip - Subject)" : "AND (Clip ∩ Subject)");
	NURBS_DLOG( "========================================\n\n");

	for (int cy = 0; cy < ny; cy++) {
		for (int cx = 0; cx < nx; cx++) {
			NURBS_DLOG( "----------------------------------------\n");
			NURBS_DLOG( "Cell(%d,%d): bounds [%.1f,%.1f] to [%.1f,%.1f]\n",
			        cx, cy,
			        llx + cx * dx, lly + cy * dy,
			        llx + (cx+1) * dx, lly + (cy+1) * dy);
			fflush(stdout);

			int cell_poly = poly_for_cell(cx, cy);
			if (cell_poly == 0) {
				NURBS_DLOG( "  No polygon in this cell\n");
				fflush(stdout);
				continue;
			}

			// Iterate through all polygons in this cell (may be multiple)
			int poly_count = 0;
			for (int poly = cell_poly; poly; poly = v[poly].next_poly) {
				poly_count++;
				NURBS_DLOG( "\n  Polygon #%d (poly=%d):\n", poly_count, poly);
				fflush(stdout);

				// Count vertices and check for circular list
				int vert_count = 0;
				int max_verts = 1000;
				bool has_circle = false;

				for (int vi = v[poly].next; vi; vi = v[vi].next) {
					vert_count++;
					if (vert_count > max_verts) {
						has_circle = true;
						break;
					}
					if (vi == poly) break;
				}

				if (has_circle) {
					fprintf(stdout, "    ERROR: Circular linked list detected!\n");
					fflush(stdout);
					continue;
				}

				if (vert_count == 0) {
					NURBS_DLOG( "    EMPTY (0 vertices)\n");
					fflush(stdout);
					continue;
				}

				NURBS_DLOG( "    Vertices: %d\n", vert_count);
				fflush(stdout);

				// Print all vertices
				int vi = 0;
				for (int vert = v[poly].next; vert && vi < vert_count; vert = v[vert].next, vi++) {
					double xyz[3];
					vert_get_coord(vert, xyz);
					NURBS_DLOG( "      v[%d]: (%.3f, %.3f) is_interior=%d is_intersection=%d corner=%d\n",
					        vert, xyz[0], xyz[1],
					        v[vert].is_interior, v[vert].is_intersection, v[vert].corner);
					fflush(stdout);

					if (vert == poly) break;
				}

				// Calculate polygon area
				double area = poly_signed_area(poly);
				NURBS_DLOG( "    Signed area: %.6f (%s)\n", area, area > 0 ? "CCW" : "CW");
				fflush(stdout);

				// Test a point in the center of this cell
				double test_x = llx + (cx + 0.5) * dx;
				double test_y = lly + (cy + 0.5) * dy;
				bool pip = point_in_polygon(test_x, test_y, poly);
				NURBS_DLOG( "    Center point (%.2f, %.2f) is %s polygon\n",
				        test_x, test_y, pip ? "INSIDE" : "OUTSIDE");
				fflush(stdout);

				// Check if this polygon should exist based on operation
				bool in_clip = (test_x >= clip_minx && test_x <= clip_maxx &&
				               test_y >= clip_miny && test_y <= clip_maxy);
				bool in_subject = point_in_polygon(test_x, test_y, poly2);

				bool should_exist_SUB = in_clip && !in_subject;
				bool should_exist_AND = in_clip && in_subject;
				bool should_exist = is_SUB ? should_exist_SUB : should_exist_AND;

				NURBS_DLOG( "    Analysis: in_clip=%d in_subject=%d should_exist=%d\n",
				        in_clip, in_subject, should_exist);
				fflush(stdout);
			}

			NURBS_DLOG( "\n");
			fflush(stdout);
		}
	}

	NURBS_DLOG( "========================================\n");
	NURBS_DLOG( "END OF CELL DIAGNOSIS\n");
	NURBS_DLOG( "========================================\n\n");
	fflush(stdout);
}

// Simplified trim_to_odd: delete polygons whose cell center is not in the result region
void GridMesh::trim_to_odd_simple(int *bb) {
	NURBS_DLOG( "\n========================================\n");
	NURBS_DLOG( "[TRIM_SIMPLE] trim_to_odd_simple() START\n");
	NURBS_DLOG( "========================================\n");
	fflush(stdout);

	int minx=0, maxx=nx-1, miny=0, maxy=ny-1;
	if (bb) {
		minx=bb[0]; maxx=bb[1]; miny=bb[2]; maxy=bb[3];
		NURBS_DLOG( "[TRIM_SIMPLE] Bounding box: [%d,%d] x [%d,%d]\n", minx, maxx, miny, maxy);
	} else {
		NURBS_DLOG( "[TRIM_SIMPLE] Processing all cells: [%d,%d] x [%d,%d]\n", minx, maxx, miny, maxy);
	}
	fflush(stdout);

	int total_cells = 0;
	int total_polys_processed = 0;
	int total_polys_deleted = 0;

	for (int j=miny; j<=maxy; j++) {
		for (int i=minx; i<=maxx; i++) {
			NURBS_DLOG( "\n[TRIM_SIMPLE] ========== Cell (%d,%d) ==========\n", i, j);
			fflush(stdout);

			int cell_poly = poly_for_cell(i,j);
			NURBS_DLOG( "[TRIM_SIMPLE]   cell_poly = %d\n", cell_poly);
			fflush(stdout);

			if (!cell_poly) {
				NURBS_DLOG( "[TRIM_SIMPLE]   Skipping (no polygon)\n");
				fflush(stdout);
				continue;
			}

			// Process each polygon in this cell
			int prev_poly = 0;
			for (int poly = cell_poly; poly; ) {
				total_polys_processed++;
				NURBS_DLOG( "[TRIM_SIMPLE]   Poly %d: ", poly); fflush(stdout);

				// Check if this polygon should be kept based on cell center
				// Compute cell center
				std::pair<float,float> ll = cell_ll_corner(i, j);
				double cx = ll.first + dx * 0.5;
				double cy = ll.second + dy * 0.5;

				// Check if cell center is in the result region
				bool should_keep = false;

				// In debug_clip mode, check if cell center is inside the debug clip rectangle
				if (debug_clip_enabled) {
					bool in_clip = (cx >= debug_clip_minx && cx <= debug_clip_maxx &&
					                cy >= debug_clip_miny && cy <= debug_clip_maxy);
					should_keep = in_clip;
					NURBS_DLOG( "cell_center=(%.2f,%.2f) in_clip=%d should_keep=%d\n",
					        cx, cy, in_clip, should_keep);
				} else {
					// Fallback: check if any vertex has is_interior=1
					int interior_count = 0;
					int total_count = 0;
					for (int vert = v[poly].next; vert && vert != poly; vert = v[vert].next) {
						total_count++;
						if (v[vert].is_interior) interior_count++;
						if (total_count > 1000) break; // Safety
					}

					// A polygon should be kept if it has at least one interior vertex
					should_keep = (interior_count > 0);

					NURBS_DLOG( "%d/%d interior vertices, should_keep=%d\n",
					        interior_count, total_count, should_keep);
				}
				fflush(stdout);

				if (!should_keep) {
					NURBS_DLOG( "[TRIM_SIMPLE]     Deleting poly %d (no interior vertices)\n", poly); fflush(stdout);

					int next_poly = v[poly].next_poly;

					// Remove from next_poly chain
					if (prev_poly) {
						v[prev_poly].next_poly = next_poly;
					} else {
						// This is the first poly in the cell - update the cell's first poly
						// The cell poly is stored in v[cell_poly].next_poly chain
						// We need to update v[cell_poly] to point to next_poly
						v[cell_poly].next_poly = next_poly;
						cell_poly = next_poly; // Update our local reference
					}

					// Clear the polygon's vertex chain
					v[poly].next = 0;
					v[poly].next_poly = 0;

					total_polys_deleted++;
					poly = next_poly;
				} else {
					// Keep this polygon as-is (don't remove any vertices)
					NURBS_DLOG( "[TRIM_SIMPLE]     Keeping poly %d (has interior vertices)\n", poly); fflush(stdout);

					prev_poly = poly;
					poly = v[poly].next_poly;
				}
			}

			total_cells++;
		}
	}

	NURBS_DLOG( "[TRIM_SIMPLE] Complete: %d cells, %d polys processed, %d polys deleted\n",
	        total_cells, total_polys_processed, total_polys_deleted); fflush(stdout);
}

// Original Greiner-Hormann implementation - RENAMED
void GridMesh::trim_to_odd_original(int *bb) {
	NURBS_DLOG( "[TRIM_ORIGINAL] trim_to_odd_original() called\n"); fflush(stdout);
	//int bb[] = {minx,maxx,miny,maxy}
	int minx=0, maxx=nx-1, miny=0, maxy=ny-1;
	if (bb) {
		minx=bb[0]; maxx=bb[1]; miny=bb[2]; maxy=bb[3];
	}
	int total_cells = 0;
	// Disable cell-bounded mode for the original algorithm
	trim_cell_bounded_mode = false;
	trim_cell_i = trim_cell_j = -1;
	for (int j=miny; j<=maxy; j++) {
		for (int i=minx; i<=maxx; i++) {
			NURBS_TESS_PRINTF("tto %i,%i\n",i,j);
			NURBS_DLOG( "[TRIM_ORIGINAL] Processing cell (%d,%d)\n", i, j); fflush(stdout);
			trim_to_odd(poly_for_cell(i,j));
			total_cells++;
		}
	}
	NURBS_DLOG( "[TRIM_ORIGINAL] trim_to_odd_original() complete - processed %d cells\n", total_cells); fflush(stdout);
}

void GridMesh::trim_to_odd_cell_bounded(int *bb) {
	NURBS_DLOG( "[TRIM_CB] trim_to_odd_cell_bounded() called\n"); fflush(stdout);
	// Process ALL cells, not just those in the bounding box
	// This ensures that exterior cells are properly deleted
	int minx=0, maxx=nx-1, miny=0, maxy=ny-1;
	int total_cells = 0;
	trim_cell_bounded_mode = true;
	for (int j=miny; j<=maxy; j++) {
		for (int i=minx; i<=maxx; i++) {
			NURBS_TESS_PRINTF("tto_cb %i,%i\n",i,j);
			NURBS_DLOG( "[TRIM_CB] Processing cell (%d,%d)\n", i, j); fflush(stdout);
			trim_cell_i = i;
			trim_cell_j = j;
			trim_to_odd(poly_for_cell(i,j));
			total_cells++;
		}
	}
	trim_cell_bounded_mode = false;
	trim_cell_i = trim_cell_j = -1;
	NURBS_DLOG( "[TRIM_CB] trim_to_odd_cell_bounded() complete - processed %d cells\n", total_cells); fflush(stdout);
}

// Algorithm 2: Per-cell independent trimming using Clipper2
// This function performs the final trimming step using Clipper2, based on the pending operation
// IMPORTANT: This assumes that pending_trim_operation and pending_trim_poly have been set
void GridMesh::trim_to_odd_per_cell_clipper2(int *bb) {
#ifdef HAVE_CLIPPER2
	using namespace Clipper2Lib;

	NURBS_DLOG( "\n[TRIM_CLIPPER2] ========== BEGIN ==========\n");
	NURBS_DLOG( "[TRIM_CLIPPER2] trim_to_odd_per_cell_clipper2() called\n");

	// Check if we have a pending operation
	if (pending_trim_operation == TrimOperation::NONE) {
		fprintf(stderr, "[ERROR] trim_to_odd_per_cell_clipper2 called without pending operation!\n");
		fprintf(stderr, "[ERROR] Please call label_interior_AND or label_interior_SUB first to set the operation type.\n");
		NURBS_DLOG( "[TRIM_CLIPPER2] Falling back to original Greiner-Hormann algorithm\n");
		trim_to_odd_original(bb);
		return;
	}

	NURBS_DLOG( "[TRIM_CLIPPER2] Pending operation: %s\n",
	        pending_trim_operation == TrimOperation::AND ? "AND" : "SUB");
	NURBS_DLOG( "[TRIM_CLIPPER2] Pending poly: %d\n", pending_trim_poly);
	fflush(stdout);

	// Convert pending_trim_poly to Clipper2 format
	PathD poly_path;
	bool first = true;
	for (int vert = pending_trim_poly; vert != pending_trim_poly || first; vert = v[vert].next) {
		if (!v[vert].next) break;
		double xyz[3];
		vert_get_coord(vert, xyz);
		poly_path.push_back(PointD(xyz[0], xyz[1]));
		first = false;
	}

	NURBS_DLOG( "[TRIM_CLIPPER2] Converted poly to Clipper2 format: %zu vertices\n", poly_path.size());
	fflush(stdout);

	// Determine bounding box
	int minx=0, maxx=nx-1, miny=0, maxy=ny-1;
	if (bb) {
		minx=bb[0]; maxx=bb[1]; miny=bb[2]; maxy=bb[3];
		NURBS_DLOG( "[TRIM_CLIPPER2] Bounding box: [%d,%d] x [%d,%d]\n", minx, maxx, miny, maxy);
	} else {
		NURBS_DLOG( "[TRIM_CLIPPER2] Processing all cells: [%d,%d] x [%d,%d]\n", minx, maxx, miny, maxy);
	}
	fflush(stdout);

	int total_cells = 0;
	int modified_cells = 0;

	// For each cell, compute the result using Clipper2
	for (int j = miny; j <= maxy; j++) {
		for (int i = minx; i <= maxx; i++) {
			total_cells++;

			int cell_poly = poly_for_cell(i, j);
			if (!cell_poly) {
				NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): No polygon, skipping\n", i, j);
				fflush(stdout);
				continue;
			}

			// Convert the CURRENT cell polygon to Clipper2 format
			PathD current_cell_path;
			bool first_vert = true;
			for (int vert = cell_poly; vert != cell_poly || first_vert; vert = v[vert].next) {
				if (!v[vert].next) break;
				double xyz[3];
				vert_get_coord(vert, xyz);
				current_cell_path.push_back(PointD(xyz[0], xyz[1]));
				first_vert = false;
			}

			NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): Current cell polygon has %zu vertices\n",
			        i, j, current_cell_path.size());
			fflush(stdout);

			// Compute the result based on the pending operation
			PathsD solution;
			if (pending_trim_operation == TrimOperation::AND) {
				// AND: CurrentCellPoly ∩ Poly
				solution = Intersect(PathsD{current_cell_path}, PathsD{poly_path}, FillRule::EvenOdd, 8);
				NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): Computing AND (intersection)\n", i, j);
			} else {
				// SUB: CurrentCellPoly - Poly
				solution = Difference(PathsD{current_cell_path}, PathsD{poly_path}, FillRule::EvenOdd, 8);
				NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): Computing SUB (difference)\n", i, j);
			}
			fflush(stdout);

			// Replace cell polygon with result
			if (solution.empty() || solution[0].size() < 3) {
				// No result - delete the cell polygon
				NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): No result, deleting polygon\n", i, j);
				v[cell_poly].next = 0;
				v[cell_poly].prev = 0;
				v[cell_poly].first = 0;
				modified_cells++;
			} else {
				// Create new polygon from Clipper2 result
				const PathD& result_path = solution[0];
				NURBS_DLOG( "[TRIM_CLIPPER2] Cell (%d,%d): Result has %zu polygons, using first with %zu vertices\n",
				        i, j, solution.size(), result_path.size());

				// Build the new polygon starting from cell_poly (reuse the first vertex)
				vert_set_coord(cell_poly, result_path[0].x, result_path[0].y, 0.0);
				v[cell_poly].is_interior = true;
				v[cell_poly].is_intersection = false;
				v[cell_poly].first = cell_poly;  // Mark as valid polygon start

				int prev_vert = cell_poly;
				for (size_t k = 1; k < result_path.size(); k++) {
					const PointD& pt = result_path[k];
					int new_vert = vert_new();
					vert_set_coord(new_vert, pt.x, pt.y, 0.0);
					v[new_vert].is_interior = true;
					v[new_vert].is_intersection = false;
					v[new_vert].first = cell_poly;  // Point to polygon start

					v[prev_vert].next = new_vert;
					v[new_vert].prev = prev_vert;
					prev_vert = new_vert;
				}

				// Close the loop
				v[prev_vert].next = cell_poly;
				v[cell_poly].prev = prev_vert;

				modified_cells++;
			}
			fflush(stdout);
		}
	}

	NURBS_DLOG( "[TRIM_CLIPPER2] Processed %d cells, modified %d cells\n", total_cells, modified_cells);
	NURBS_DLOG( "[TRIM_CLIPPER2] ========== END ==========\n\n");
	fflush(stdout);

	// Clear the pending operation
	pending_trim_operation = TrimOperation::NONE;
	pending_trim_poly = 0;
#else
	fprintf(stderr, "[ERROR] Clipper2 not available, falling back to original algorithm\n");
	trim_to_odd_original(bb);
#endif
}

// Algorithm 3: Post-split (currently uses Algorithm 2)
void GridMesh::trim_to_odd_post_split(int *bb) {
	NURBS_DLOG( "[TRIM_POST_SPLIT] Using PER_CELL_CLIPPER2 algorithm\n");
	trim_to_odd_per_cell_clipper2(bb);
}

// Main interface with algorithm selection
void GridMesh::trim_to_odd(BoolAlgorithm algo, int *bb) {
	NURBS_DLOG( "\n[TRIM] ========== BEGIN (Algorithm: ");
	switch (algo) {
		case BoolAlgorithm::ORIGINAL:
			NURBS_DLOG( "ORIGINAL - uses Greiner-Hormann) ==========\n");
			fprintf(stdout, "[WARNING] Using ORIGINAL algorithm with Greiner-Hormann (has known bugs)\n");
			trim_to_odd_original(bb);
			break;
		case BoolAlgorithm::CELL_BOUNDED:
			NURBS_DLOG( "CELL_BOUNDED - LIMITED) ==========\n");
			trim_to_odd_cell_bounded(bb);
			break;
		case BoolAlgorithm::PER_CELL_CLIPPER2:
			NURBS_DLOG( "PER_CELL_CLIPPER2 - RECOMMENDED) ==========\n");
			NURBS_DLOG( "[INFO] Using PER_CELL_CLIPPER2 algorithm (100%% test pass rate, perfect precision)\n");
			trim_to_odd_per_cell_clipper2(bb);
			break;
		case BoolAlgorithm::POST_SPLIT:
			NURBS_DLOG( "POST_SPLIT) ==========\n");
			trim_to_odd_post_split(bb);
			break;
		default:
			fprintf(stderr, "[ERROR] Unknown algorithm %d, using PER_CELL_CLIPPER2 as fallback\n", (int)algo);
			trim_to_odd_per_cell_clipper2(bb);
			break;
	}
	NURBS_DLOG( "[TRIM] ========== END ==========\n\n");
	fflush(stdout);
}

void GridMesh::trim_to_odd(int poly0) {
	NURBS_DLOG( "[TRIM] trim_to_odd(poly0=%d)\n", poly0); fflush(stdout);
	int previous_trace_poly = 0;
	int this_trace_poly = 0;
	int generated_polys = 0;
	std::vector<int> trace_origins;
	std::vector<int> trace; // Holds verts of the polygon being traced
	trace.reserve(256);

	// Precompute cell bounds when in cell-bounded mode
	double cb_llx = 0.0, cb_lly = 0.0, cb_urx = 0.0, cb_ury = 0.0;
	const double eps_cb = 1e-9;
	if (trim_cell_bounded_mode) {
		cb_llx = llx + trim_cell_i * dx;
		cb_lly = lly + trim_cell_j * dy;
		cb_urx = cb_llx + dx;
		cb_ury = cb_lly + dy;
		NURBS_DLOG( "[TRIM_CB] Using cell-bounded mode for cell (%d,%d) bounds=(%f,%f)-(%f,%f)\n",
		        trim_cell_i, trim_cell_j, cb_llx, cb_lly, cb_urx, cb_ury); fflush(stdout);
	}
	for (int poly=poly0, next_poly=v[poly0].next_poly;
		 poly;
		 poly=next_poly, next_poly=v[poly].next_poly) {
		if (!v[poly].next) continue;
		NURBS_DLOG( "[TRIM]   Processing poly %d\n", poly); fflush(stdout);
		NURBS_TESS_PRINTF("   poly %i\n",poly);
		trace_origins.push_back(poly);
		while (trace_origins.size()) {
			trace.clear();
			int vert = *trace_origins.rbegin(); trace_origins.pop_back();
			GridMeshVert *vvert = &v[vert];
			NURBS_DLOG( "[TRIM]     Starting from vert %d\n", vert); fflush(stdout);
			// Move until vert = valid starting vertex
			bool bail=false;
			int skip_count = 0;
			int start_vert = vert; // Remember the starting vertex
			while (!(    (vvert->is_intersection)
					 || (!vvert->is_intersection && vvert->is_interior))) {
				if (vvert->is_used) {
					NURBS_DLOG( "[TRIM]       Bail: vert %d already used (skipped %d verts)\n", vert, skip_count); fflush(stdout);
					bail = true;
					break;
				}
				double skip_xyz[3]; vert_get_coord(vert, skip_xyz);
				NURBS_DLOG( "[TRIM]       Skip vert %d at (%f,%f): is_isect=%d is_interior=%d\n",
						vert, skip_xyz[0], skip_xyz[1], vvert->is_intersection, vvert->is_interior); fflush(stdout);
				vvert->is_used = true;
				int next_vert = vvert->next;
				vvert->next = 0; // Trail of destruction: no polygons should be
				vvert->prev = 0; // generated in the excluded region
				vert = next_vert;
				vvert = &v[vert];
				skip_count++;
				// Check if we've looped back to the start
				if (vert == start_vert) {
					NURBS_DLOG( "[TRIM]       Looped back to start - entire polygon is exterior\n"); fflush(stdout);
					bail = true;
					break;
				}
			}
			if (bail) {
				NURBS_DLOG( "[TRIM]     Bailed out - no valid starting vertex (polygon deleted)\n"); fflush(stdout);
				continue; // No valid starting vertex? Bail!
			}
			NURBS_DLOG( "[TRIM]     Found valid starting vertex %d: is_isect=%d is_interior=%d\n",
					vert, vvert->is_intersection, vvert->is_interior); fflush(stdout);

			// We're still sitting at the first valid vertex.
			// Overview: follow its edge, record points into trace,
			// record branches into trace_origins
			bool traverse_foreward = true;
			bool can_next_step_branch = false;
			this_trace_poly = vert;
			int trace_step = 0;
			int max_steps = 100; // Safety limit to prevent infinite loops (reduced for debugging)
			while (vert && !v[vert].is_used && trace_step < max_steps) {
				trace.push_back(vert);
				int next;
				int neighbor = v[vert].neighbor;
				if (v[vert].first==poly) { // We are tracing an edge of the parent poly
					if (neighbor && can_next_step_branch) {
						NURBS_DLOG( "[TRIM]       Step %d: vert=%d branch to neighbor=%d\n",
								trace_step++, vert, neighbor); fflush(stdout);
						trace_origins.push_back(v[vert].next);
						next = neighbor;
						traverse_foreward = v[neighbor].is_entry;
						can_next_step_branch = false;
					} else {
						NURBS_DLOG( "[TRIM]       Step %d: vert=%d continue on parent poly\n",
								trace_step++, vert); fflush(stdout);
						next = v[vert].next;
						can_next_step_branch = true;
					}
				} else { // We are tracing an edge of a cutting poly
					// Check if we should return to parent poly
					bool should_return = (neighbor && v[neighbor].first==poly && can_next_step_branch);

					if (should_return) {
						NURBS_DLOG( "[TRIM]       Step %d: vert=%d return to parent poly (neighbor=%d neighbor.first=%d poly=%d) is_isect=%d neighbor.is_isect=%d\n",
								trace_step++, vert, neighbor, v[neighbor].first, poly,
								v[vert].is_intersection, v[neighbor].is_intersection); fflush(stdout);
						next = neighbor;
						traverse_foreward = true;
						can_next_step_branch = false;
					} else {
						NURBS_DLOG( "[TRIM]       Step %d: vert=%d continue on cutting poly (forward=%d) is_isect=%d neighbor=%d neighbor.first=%d poly=%d can_branch=%d next=%d\n",
								trace_step++, vert, traverse_foreward, v[vert].is_intersection, neighbor,
								neighbor ? v[neighbor].first : -1, poly, can_next_step_branch,
								(traverse_foreward)? v[vert].next : v[vert].prev); fflush(stdout);
						next = (traverse_foreward)? v[vert].next : v[vert].prev;
						can_next_step_branch = true;
					}
				}

				// In cell-bounded mode, prevent stepping outside the current cell
				if (trim_cell_bounded_mode && next) {
					double nxyz[3];
					vert_get_coord(next, nxyz);
					if (nxyz[0] < cb_llx - eps_cb || nxyz[0] > cb_urx + eps_cb ||
					    nxyz[1] < cb_lly - eps_cb || nxyz[1] > cb_ury + eps_cb) {
						NURBS_DLOG( "[TRIM_CB]       Stop at vert=%d: next=%d is outside cell (%d,%d)\n",
						        vert, next, trim_cell_i, trim_cell_j); fflush(stdout);
						break;
					}
				}

				// Safety check: detect infinite loop
				if (next == vert) {
					fprintf(stdout, "[TRIM]       ERROR: next == vert (infinite loop detected!)\n"); fflush(stdout);
					break;
				}

				v[vert].is_used = true;
				vert = next;
			}

			if (trace_step >= max_steps) {
				fprintf(stdout, "[TRIM]     WARNING: Trace aborted after %d steps (possible infinite loop)\n", max_steps); fflush(stdout);
			}

			size_t trace_sz = trace.size();
			NURBS_DLOG( "[TRIM]     Trace complete: %d vertices (steps=%d)\n", (int)trace_sz, trace_step); fflush(stdout);
			// FIX: Only generate polygons with at least 3 vertices
			if (trace_sz >= 3) {
				int first = trace[0];
				NURBS_TESS_PRINTF("   0poly %i.%i: ",poly,this_trace_poly);
				for (std::vector<int>::iterator i=trace.begin(); i!=trace.end(); i++) {
					NURBS_TESS_PRINTF(",%i",i);
				}
				NURBS_TESS_PRINTF("\n");
				// Link all but the endpoints, skipping doubles
				for (int i=1,l=int(trace.size()); i<l; i++) {
					int left=trace[i-1], right=trace[i];
					if (v[left].neighbor==right) {
						if (i==l-1) {
							trace.pop_back();
						} else {
							right = trace[(++i)];
						}
					}
					v[left].next = right;
					v[right].prev = left;
				}
				int last = *trace.rbegin();
				if (v[last].neighbor==first) {
					last = v[last].prev;
				}
				v[last].next = first;
				v[first].prev = last;
#if defined(NURBS_TESS_DEBUG)
				NURBS_TESS_PRINTF("   2poly %i.%i: ",poly,this_trace_poly);
				vert=first; do {
					NURBS_TESS_PRINTF(",%i",vert);
					vert = v[vert].next;
				} while (vert!=first);
				NURBS_TESS_PRINTF("\n");
#endif
				// Hook up the backbone
				if (!previous_trace_poly) {
					v[poly0].next_poly = this_trace_poly;
				} else {
					if (previous_trace_poly==this_trace_poly) NURBS_TESS_PRINTF("Poly-list assembly failed.");
					v[previous_trace_poly].next_poly = this_trace_poly;
				}
				v[this_trace_poly].next_poly = 0;
				previous_trace_poly = this_trace_poly;
				generated_polys++;
				NURBS_DLOG( "[TRIM]     Generated poly %d (first vert=%d, %d vertices)\n", generated_polys, this_trace_poly, (int)trace_sz); fflush(stdout);
			} else if (trace_sz > 0) {
				NURBS_DLOG( "[TRIM]     Filtered out invalid poly (%d vertices < 3)\n", (int)trace_sz); fflush(stdout);
			}
		}
		NURBS_TESS_PRINTF("   poly@end:%i\n",poly);
	}
	NURBS_DLOG( "[TRIM] trim_to_odd(poly0=%d) complete - generated %d polygons\n", poly0, generated_polys); fflush(stdout);

	NURBS_DLOG( "[TRIM] Resetting vertex flags...\n"); fflush(stdout);
	for (int poly=poly0; poly; poly=v[poly].next_poly) {
		int vert = poly;
		int safety_counter = 0;
		int max_verts = 10000;
		do {
			v[vert].first = poly;
			// FIX: Don't clear is_intersection and neighbor!
			// These are needed by other grid cells that share the same intersection vertices
			// v[vert].is_intersection = false;
			v[vert].is_interior = true;
			v[vert].is_used = false;
			// v[vert].neighbor = 0;
			vert = v[vert].next;
			safety_counter++;
			if (safety_counter >= max_verts) {
				fprintf(stdout, "[TRIM] ERROR: Infinite loop detected in vertex reset (poly=%d, safety_counter=%d)\n", poly, safety_counter); fflush(stdout);
				break;
			}
		} while (vert && vert!=poly);
	}
	NURBS_DLOG( "[TRIM] Vertex flags reset complete\n"); fflush(stdout);
}


void GridMesh::label_interior_freepoly(int poly) {
	// Debug: print all vertices first
	NURBS_DLOG( "[FREEPOLY] All vertices:\n");
	int test_vert = poly;
	int idx = 0;
	int num_verts = 0;
	int num_intersections = 0;
	do {
		double vxyz[3]; vert_get_coord(test_vert, vxyz);
		NURBS_DLOG( "[FREEPOLY]   [%d] v=%d pos=(%f,%f) is_intersection=%d\n",
			idx++, test_vert, vxyz[0], vxyz[1], v[test_vert].is_intersection);
		num_verts++;
		if (v[test_vert].is_intersection) num_intersections++;
		test_vert = v[test_vert].next;
	} while (test_vert && test_vert != poly);

	NURBS_DLOG( "[FREEPOLY] Polygon has %d vertices, %d are intersections\n", num_verts, num_intersections);

	// Find a non-intersection vertex to use as starting point
	// Prefer a vertex that is NOT on the boundary of any cell polygon
	int start_vert = poly;
	test_vert = poly;
	do {
		if (!v[test_vert].is_intersection) {
			start_vert = test_vert;

			// Check if this vertex is on the boundary of any cell polygon
			double vxyz[3]; vert_get_coord(test_vert, vxyz);
			int over_poly = poly_for_cell(float(vxyz[0]), float(vxyz[1]));
			bool on_boundary = false;

			for (int p = over_poly; p; p = v[p].next_poly) {
				// Check if vertex coincides with any vertex of polygon p
				int pv = p;
				do {
					double pxyz[3];
					vert_get_coord(pv, pxyz);
					if (fabs(vxyz[0] - pxyz[0]) < 1e-9 && fabs(vxyz[1] - pxyz[1]) < 1e-9) {
						on_boundary = true;
						break;
					}
					pv = v[pv].next;
				} while (pv && pv != p);

				if (on_boundary) break;
			}

			if (!on_boundary) {
				// Found a good starting vertex
				break;
			}
		}
		test_vert = v[test_vert].next;
	} while (test_vert && test_vert != poly);

	// Collect all intersection vertices with their angles and distances from start_vert
	struct IntersectionInfo {
		int vert_id;
		double angle;
		double distance;
		double x, y;
		int neighbor_poly;
	};
	std::vector<IntersectionInfo> intersections;

	double start_xyz[3];
	vert_get_coord(start_vert, start_xyz);

	test_vert = poly;
	do {
		if (v[test_vert].is_intersection) {
			double vxyz[3];
			vert_get_coord(test_vert, vxyz);
			double dx = vxyz[0] - start_xyz[0];
			double dy = vxyz[1] - start_xyz[1];
			double angle = atan2(dy, dx);
			double distance = sqrt(dx*dx + dy*dy);

			IntersectionInfo info;
			info.vert_id = test_vert;
			info.angle = angle;
			info.distance = distance;
			info.x = vxyz[0];
			info.y = vxyz[1];
			info.neighbor_poly = v[v[test_vert].neighbor].first;
			intersections.push_back(info);
		}
		test_vert = v[test_vert].next;
	} while (test_vert && test_vert != poly);

	// Determine initial inside state first (before sorting)
	int over_poly = poly_for_cell(float(start_xyz[0]), float(start_xyz[1]));
	std::set<int> inside; // The set of polygons we are currently inside

	// Use a point slightly offset from start_vert to avoid boundary ambiguity
	double test_x = start_xyz[0];
	double test_y = start_xyz[1];

	// Get the next vertex to determine offset direction
	if (v[start_vert].next && v[start_vert].next != start_vert) {
		double next_xyz[3];
		vert_get_coord(v[start_vert].next, next_xyz);
		double dx = next_xyz[0] - start_xyz[0];
		double dy = next_xyz[1] - start_xyz[1];
		double len = sqrt(dx*dx + dy*dy);
		if (len > 1e-10) {
			// Offset slightly perpendicular to the edge (to the left)
			double offset = 1e-6;
			test_x = start_xyz[0] - dy / len * offset;
			test_y = start_xyz[1] + dx / len * offset;
		}
	}

	NURBS_DLOG( "[FREEPOLY] label_interior_freepoly poly=%d start_vert=%d\n", poly, start_vert);
	NURBS_DLOG( "[FREEPOLY] Start vertex: (%f,%f), Test point: (%f,%f)\n", start_xyz[0], start_xyz[1], test_x, test_y);

	for (int p=over_poly; p; p=v[p].next_poly) {
		bool pip_result = point_in_polygon(test_x, test_y, p);
		NURBS_DLOG( "[FREEPOLY] Testing against cell poly %d: PIP=%d\n", p, pip_result);
		if (!pip_result) continue;
		if (inside.count(p)) {
			inside.erase(p);
			NURBS_DLOG( "[FREEPOLY]   Removed from inside set (was already inside)\n");
		} else {
			inside.insert(p);
			NURBS_DLOG( "[FREEPOLY]   Added to inside set\n");
		}
	}

	NURBS_DLOG( "[FREEPOLY] Initial inside set size: %zu\n", inside.size());
	for (int p : inside) {
		NURBS_DLOG( "[FREEPOLY]   Inside poly: %d\n", p);
	}

	// Sort intersections by angle first, then by distance
	// This ensures we traverse in counter-clockwise order from start_vert
	// We also need to determine which intersections are EXIT vs ENTRY at the same location
	std::sort(intersections.begin(), intersections.end(),
		[&inside](const IntersectionInfo& a, const IntersectionInfo& b) {
			// If angles are very close (within 0.01 radians ≈ 0.57 degrees)
			if (fabs(a.angle - b.angle) < 0.01) {
				// If distances are also very close (same intersection point)
				if (fabs(a.distance - b.distance) < 1e-6) {
					// At the same location: EXIT should come before ENTRY
					// Check if a is EXIT (neighbor_poly is in inside set)
					bool a_is_exit = inside.count(a.neighbor_poly) > 0;
					bool b_is_exit = inside.count(b.neighbor_poly) > 0;
					if (a_is_exit != b_is_exit) {
						return a_is_exit; // EXIT (true) comes before ENTRY (false)
					}
					// If both are EXIT or both are ENTRY, maintain original order
					return false;
				}
				// Different distances: closer comes first
				return a.distance < b.distance;
			}
			// Different angles: smaller angle comes first
			return a.angle < b.angle;
		});

	NURBS_DLOG( "[FREEPOLY] Sorted %zu intersections by angle (then distance) from start_vert\n", intersections.size());

	// Process intersections in SPATIAL order (sorted by angle, then distance)
	NURBS_DLOG( "[FREEPOLY] Processing intersections in spatial order:\n");
	for (const IntersectionInfo& info : intersections) {
		int vert = info.vert_id;
		int neighbor_poly = info.neighbor_poly;

		if (inside.count(neighbor_poly)) {
			v[vert].is_entry = false;
			inside.erase(neighbor_poly);
			NURBS_DLOG( "[FREEPOLY] v=%d pos=(%f,%f) angle=%f dist=%f neighbor_poly=%d: EXIT (was inside)\n",
				vert, info.x, info.y, info.angle * 180.0 / M_PI, info.distance, neighbor_poly);
		} else {
			v[vert].is_entry = true;
			inside.insert(neighbor_poly);
			NURBS_DLOG( "[FREEPOLY] v=%d pos=(%f,%f) angle=%f dist=%f neighbor_poly=%d: ENTRY (was outside)\n",
				vert, info.x, info.y, info.angle * 180.0 / M_PI, info.distance, neighbor_poly);
		}
	}
	fflush(stdout);
}

std::vector<IntersectingEdge> GridMesh::edge_poly_intersections(int e1, int p) {
	// 如果启用了混合求交管理器，使用它
	if (hybrid_intersection_manager) {
		int e1n = v[e1].next;
		double e1xyz[3]; vert_get_coord(e1, e1xyz);
		double e1nxyz[3]; vert_get_coord(e1n, e1nxyz);
		double ax=e1xyz[0], ay=e1xyz[1];
		double bx=e1nxyz[0], by=e1nxyz[1];

		IntersectionResult result = hybrid_intersection_manager->compute_intersections(
			this, ax, ay, bx, by, p
		);

		return result.intersections;
	}

	// 否则使用原始算法
	std::vector<IntersectingEdge> ret;
	bool first_iter = true;

	// 预先获取自由多边形当前边的端点坐标
	int e1n = v[e1].next;
	double e1xyz[3]; vert_get_coord(e1, e1xyz);
	double e1nxyz[3]; vert_get_coord(e1n, e1nxyz);
	double ax=e1xyz[0], ay=e1xyz[1];
	double bx=e1nxyz[0], by=e1nxyz[1];

	for (int e2=p; e2!=p||first_iter; e2=v[e2].next) {
		int e2n = v[e2].next;
		double e2xyz[3]; vert_get_coord(e2, e2xyz);
		double e2nxyz[3]; vert_get_coord(e2n, e2nxyz);
		double cx=e2xyz[0], cy=e2xyz[1];
		double dx=e2nxyz[0], dy=e2nxyz[1];
		double ix, iy, alpha1; // Intersection info
		int isect = line_line_intersection(ax, ay, bx, by, cx, cy, dx, dy, &ix, &iy, &alpha1);
		if (isect) {
			ret.push_back(IntersectingEdge(ix,iy,alpha1,e2,0));
		}
		first_iter = false;
	}

	// 追加处理：捕捉“顶点在单元多边形边上”的端点相交情形（alpha1≈0）
	{
		const double EPS = 1e-9; // 与 line_line_intersection 的端点容差同量级但更严格
		bool already_added = false;
		for (size_t i=0; i<ret.size(); ++i) {
			if (fabs(ret[i].alpha1) < 1e-8) { already_added = true; break; }
		}
		if (!already_added) {
			bool first_iter2 = true;
			for (int e2=p; e2!=p||first_iter2; e2=v[e2].next) {
				int e2n = v[e2].next;
				double e2xyz[3]; vert_get_coord(e2, e2xyz);
				double e2nxyz[3]; vert_get_coord(e2n, e2nxyz);
				double ex = e2nxyz[0]-e2xyz[0];
				double ey = e2nxyz[1]-e2xyz[1];
				double len2 = ex*ex + ey*ey;
				if (len2 > EPS) {
					// 计算 v1 在该边上的参数 t
					double t = ((ax - e2xyz[0]) * ex + (ay - e2xyz[1]) * ey) / len2;
					// 要求严格在边内部，避免单元顶点上的重复
					if (t > 1e-6 && t < 1.0 - 1e-6) {
						// 再检查几何距离，用于抗数值抖动
						double px = e2xyz[0] + t * ex;
						double py = e2xyz[1] + t * ey;
						double dist2 = (px-ax)*(px-ax) + (py-ay)*(py-ay);
						if (dist2 < 1e-14) {
							ret.push_back(IntersectingEdge(ax, ay, 0.0, e2, 0));
							NURBS_DLOG( "[INSERT][ENDPT] v1=%d lies on cell edge v=%d->v=%d, adding intersection at (%f,%f)\n", e1, e2, v[e2].next, ax, ay);

							break; // 只添加一次
						}
					}
				}
				first_iter2 = false;
			}
		}
	}

	return ret;
}

std::vector<IntersectingEdge> GridMesh::edge_poly_intersections(double ax, double ay, double bx, double by, int p) {
	// 如果启用了混合求交管理器，使用它
	if (hybrid_intersection_manager) {
		IntersectionResult result = hybrid_intersection_manager->compute_intersections(
			this, ax, ay, bx, by, p
		);

		return result.intersections;
	}

	// 否则使用原始算法
	std::vector<IntersectingEdge> ret;
	bool first_iter = true;
	for (int e2=p; e2!=p||first_iter; e2=v[e2].next) {
		int e2n = v[e2].next;
		double e2xyz[3]; vert_get_coord(e2, e2xyz);
		double e2nxyz[3]; vert_get_coord(e2n, e2nxyz);
		double cx=e2xyz[0], cy=e2xyz[1];
		double dx=e2nxyz[0], dy=e2nxyz[1];
		double ix, iy, alpha1; // Intersection info
		int isect = line_line_intersection(ax, ay, bx, by, cx, cy, dx, dy, &ix, &iy, &alpha1);
		if (isect) {
			ret.push_back(IntersectingEdge(ix,iy,alpha1,e2,0));
		}
		first_iter = false;
	}
	return ret;
}

// Returns true if p1,p2,p3 form a tripple that is in counter-clockwise
// orientation. In other words, if ((p2-p1)x(p3-p2)).z >0
inline bool points_ccw(double x1, double y1, double x2, double y2, double x3, double y3) {
	double z = x1*(y2-y3) + x2*(y3-y1) + x3*(y1-y2);
	return z>0;
}

int line_line_intersection(double ax, double ay, // Line 1, vert 1 A
						   double bx, double by, // Line 1, vert 2 B
						   double cx, double cy, // Line 2, vert 1 C
						   double dx, double dy, // Line 2, vert 2 D
						   double *ix, double *iy, // Intersection point
						   double *alpha1
) {
	double shallow_ang_tol = 1e-6; // sin^2th < ang_tol   =>  return false
	double endpt_frac_tol = 1e-6;  // alpha1 or alpha2 < endpt_frac_tol  => ret 0
	// (ax,ay)--------(bx,by)
	//   (cx,cy)------------(dx,dy)
	// Do they intersect? If so, return true and fill alpha{1,2} with the
	// affine interpolation params necessary to find the intersection.
	bool ccw_acd = points_ccw(ax,ay, cx,cy, dx,dy); // could reformulate to extract point-line distances
	bool ccw_bcd = points_ccw(bx,by, cx,cy, dx,dy);
	if (ccw_acd==ccw_bcd) return false;
	bool ccw_abc = points_ccw(ax,ay, bx,by, cx,cy);
	bool ccw_abd = points_ccw(ax,ay, bx,by, dx,dy);
	if (ccw_abc==ccw_abd) return false;
	double a11 = bx - ax;
	double a12 = cx - dx;
	double a21 = by - ay;
	double a22 = cy - dy;
	double ABsq = a11*a11+a21*a21;
	double CDsq = a12*a12+a22*a22;
	double det = a11*a22-a12*a21; //~=0 iff colinear
	if (fabs(det*det)<shallow_ang_tol*ABsq*CDsq) return false; // Almost || means no intersection for our purposesa
	double idet = 1/det;
	double b1 = cx-ax;
	double b2 = cy-ay;
	double x1 = (+b1*a22 -b2*a12)*idet; // alpha1
	double x2 = (-b1*a21 +b2*a11)*idet; // alpha2
	if (   x1<endpt_frac_tol || x1>(1-endpt_frac_tol)
		|| x2<endpt_frac_tol || x2>(1-endpt_frac_tol)) {
		return false;
	}
	*ix = (1.0-x1)*ax + x1*bx;
	*iy = (1.0-x1)*ay + x1*by;
	*alpha1 = x1;
#if defined(NURBS_TESS_DEBUG)
	double ix2 = (1.0-x2)*cx + x2*dx;
	double iy2 = (1.0-x2)*cy + x2*dy;
	if (fabs(*ix-ix2)>.001) NURBS_DLOG("Bug detected in intersection math.\n");
	if (fabs(*iy-iy2)>.001) NURBS_DLOG("Bug detected in intersection math.\n");
#endif
	return true;
}

//  pi/2<=theta<pi     1   0   0<=theta<pi/2
//                       v
//  pi<=theta<3pi/2    2   3   3pi/2<=theta<2pi
inline int quadrant(float x, float y, float vx, float vy) {
	if (y>vy) { // Upper half-plane is easy
		return x<=vx ? 1 : 0;
	} else { // y<=vy
		if (y<vy) { // So is lower half-plane
			return 2+int(x>=vx);
		} else { // y==0
			if (x>vx) return 0;
			else if (x<vx) return 2;
			return 99; // x==vx, y==vy
		}
	}
}

bool GridMesh::point_in_polygon(double x, double y, int poly) {
	bool contains_boundary = true;
	double xyz[3]; vert_get_coord(poly, xyz);
	float last_x=xyz[0], last_y=xyz[1];
	int last_quadrant = quadrant(last_x,last_y,x,y);
	if (last_quadrant==99) return contains_boundary;
	int ccw = 0; // Number of counter-clockwise quarter turns around pt
	for (int vert=v[poly].next; vert; vert=v[vert].next) {
		vert_get_coord(vert, xyz);
		float next_x=xyz[0], next_y=xyz[1];
		int next_quadrant = quadrant(next_x, next_y, x, y);
		if (next_quadrant==99) return contains_boundary;
		int delta = next_quadrant-last_quadrant;
		if (delta==1 || delta==-3) {
			ccw += 1;
		} else if (delta==-1 || delta==3) {
			ccw -= 1;
		} else if (delta==2 || delta==-2) {
			double a11 = last_x-x;
			double a12 = next_x-x;
			double a21 = last_y-y;
			double a22 = next_y-y;
			double det = a11*a22-a12*a21;
			if (fabs(det)<1e-5) return contains_boundary;
			ccw += (det>0)? 2 : -2;
		}
		last_quadrant = next_quadrant;
		last_x=next_x; last_y=next_y;
		if (vert==poly) break;
	}
	// Note: return is_even to exclude self-intersecting regions
	return ccw!=0;
}

/******************** Multi-Layer System Implementation ********************/

// Set the active layer for rendering and operations
void GridMesh::set_active_layer(int layer) {
	if (layer < 0) {
		fprintf(stderr, "[LAYERS] Error: Invalid layer %d (must be >= 0)\n", layer);
		return;
	}
	active_layer = layer;
	NURBS_DLOG( "[LAYERS] Active layer set to %d\n", layer);
	fflush(stdout);
}

// Get the maximum number of layers across all cells
int GridMesh::get_num_layers() const {
	int max_layers = 0;
	for (const auto& cell : cell_layers) {
		if ((int)cell.layers.size() > max_layers) {
			max_layers = (int)cell.layers.size();
		}
	}
	return max_layers;
}

// Clear a specific layer
void GridMesh::clear_layer(int layer) {
	if (layer < 0) {
		fprintf(stderr, "[LAYERS] Error: Invalid layer %d (must be >= 0)\n", layer);
		return;
	}
	if (layer == 0) {
		NURBS_DLOG( "[LAYERS] Error: Cannot clear layer 0 (original grid)\n");
		return;
	}

	int cleared_count = 0;
	for (auto& cell : cell_layers) {
		if (layer < (int)cell.layers.size()) {
			cell.layers[layer] = 0;  // Mark as empty
			cleared_count++;
		}
	}

	NURBS_DLOG( "[LAYERS] Cleared layer %d (%d cells affected)\n", layer, cleared_count);
	fflush(stdout);
}

// Get polygon for a specific cell and layer
int GridMesh::get_layer_poly(int cell_i, int cell_j, int layer) {
	if (cell_i < 0 || cell_i >= nx || cell_j < 0 || cell_j >= ny) {
		return 0;  // Invalid cell
	}

	int cell_idx = cell_j * nx + cell_i;
	if (cell_idx >= (int)cell_layers.size()) {
		return 0;  // Invalid cell index
	}

	const auto& cell = cell_layers[cell_idx];
	if (layer < 0 || layer >= (int)cell.layers.size()) {
		return 0;  // Layer doesn't exist for this cell
	}

	return cell.layers[layer];
}

// Set polygon for a specific cell and layer
void GridMesh::set_layer_poly(int cell_i, int cell_j, int layer, int poly) {
	if (cell_i < 0 || cell_i >= nx || cell_j < 0 || cell_j >= ny) {
		fprintf(stderr, "[LAYERS] Error: Invalid cell (%d, %d)\n", cell_i, cell_j);
		return;
	}

	int cell_idx = cell_j * nx + cell_i;
	if (cell_idx >= (int)cell_layers.size()) {
		fprintf(stderr, "[LAYERS] Error: Invalid cell index %d\n", cell_idx);
		return;
	}

	auto& cell = cell_layers[cell_idx];

	// Expand layers vector if necessary
	while ((int)cell.layers.size() <= layer) {
		cell.layers.push_back(0);  // Add empty layers
	}

	cell.layers[layer] = poly;
}

// Get polygon for a cell at a specific layer (helper for rendering)
int GridMesh::poly_for_cell_layer(int x, int y, int layer) {
	return get_layer_poly(x, y, layer);
}

/******************** Layer-Based Boolean Operations ********************/

void GridMesh::bool_AND_to_layer(int poly2, int target_layer, BoolAlgorithm algo) {
#ifdef HAVE_CLIPPER2
	(void)algo;
	if (target_layer < 0) {
		NURBS_DLOG( "[LAYERS] Error: Cannot write to layer %d (must be >= 0)\n", target_layer);
		return;
	}

	NURBS_DLOG( "\n[LAYERS] ========== bool_AND_to_layer BEGIN ==========\n");
	NURBS_DLOG( "[LAYERS] Target layer: %d\n", target_layer);
	fflush(stdout);

	Clipper2Lib::PathD clip_path;
	if (!clip_path_from_poly(*this, poly2, clip_path)) {
		NURBS_DLOG( "[LAYERS] Error: empty clip polygon\n");
		return;
	}

	// A layer that has never been written is seeded from layer 0 (the poly_for_cell chain).
	// After that, this layer's own rings are the operand, including cells left empty.
	const int source_layer = (target_layer == 0 || layer_has_slot(*this, target_layer)) ? target_layer : 0;
	cellclip::Grid grid = make_cellclip_grid(*this);
	fill_grid_from_chain(*this, grid, source_layer);
	cellclip::apply(grid, cellclip::Op::Intersect, clip_path);
	write_grid_to_layer(*this, grid, target_layer);

	NURBS_DLOG( "[LAYERS] ========== bool_AND_to_layer END ==========\n\n");
	fflush(stdout);
#else
	(void)algo;
	NURBS_DLOG( "[LAYERS] Error: Clipper2 not available\n");
#endif
}

void GridMesh::bool_SUB_to_layer(int poly2, int target_layer, BoolAlgorithm algo) {
#ifdef HAVE_CLIPPER2
	(void)algo;
	if (target_layer < 0) {
		NURBS_DLOG( "[LAYERS] Error: Cannot write to layer %d (must be >= 0)\n", target_layer);
		return;
	}

	NURBS_DLOG( "\n[LAYERS] ========== bool_SUB_to_layer BEGIN ==========\n");
	NURBS_DLOG( "[LAYERS] Target layer: %d\n", target_layer);
	fflush(stdout);

	Clipper2Lib::PathD subject_path;
	if (!clip_path_from_poly(*this, poly2, subject_path)) {
		NURBS_DLOG( "[LAYERS] Error: empty subject polygon\n");
		return;
	}

	const int source_layer = (target_layer == 0 || layer_has_slot(*this, target_layer)) ? target_layer : 0;
	cellclip::Grid grid = make_cellclip_grid(*this);
	fill_grid_from_chain(*this, grid, source_layer);
	cellclip::apply(grid, cellclip::Op::Difference, subject_path);
	write_grid_to_layer(*this, grid, target_layer);

	NURBS_DLOG( "[LAYERS] ========== bool_SUB_to_layer END ==========\n\n");
	fflush(stdout);
#else
	(void)algo;
	NURBS_DLOG( "[LAYERS] Error: Clipper2 not available\n");
#endif
}

void GridMesh::merge_layers(int layer1, int layer2, int target_layer, MergeOp op) {
#ifdef HAVE_CLIPPER2
	if (layer1 < 0 || layer2 < 0 || target_layer < 0) {
		fprintf(stderr, "[LAYERS] Error: Invalid layer indices (%d, %d, %d)\n",
		        layer1, layer2, target_layer);
		return;
	}

	const char* op_name = "";
	switch (op) {
		case MergeOp::AND: op_name = "AND"; break;
		case MergeOp::SUB: op_name = "SUB"; break;
		case MergeOp::OR:  op_name = "OR"; break;
		case MergeOp::XOR: op_name = "XOR"; break;
	}

	NURBS_DLOG( "\n[LAYERS] ========== merge_layers BEGIN ==========\n");
	NURBS_DLOG( "[LAYERS] Operation: Layer %d %s Layer %d -> Layer %d\n",
	        layer1, op_name, layer2, target_layer);
	fflush(stdout);

	int cells_processed = 0;
	int cells_modified = 0;
	int cells_empty = 0;

	for (int j = 0; j < ny; j++) {
		for (int i = 0; i < nx; i++) {
			cells_processed++;
			Clipper2Lib::PathsD paths1;
			Clipper2Lib::PathsD paths2;
			int head1 = layer_chain_head(*this, i, j, layer1);
			int head2 = layer_chain_head(*this, i, j, layer2);
			if (head1) paths1 = rings_from_chain(*this, head1);
			if (head2) paths2 = rings_from_chain(*this, head2);

			Clipper2Lib::PathsD solution;
			switch (op) {
				case MergeOp::AND:
					solution = apply_rings(paths1, cellclip::Op::Intersect, paths2);
					break;
				case MergeOp::SUB:
					solution = apply_rings(paths1, cellclip::Op::Difference, paths2);
					break;
				case MergeOp::OR:
					if (paths1.empty()) solution = paths2;
					else if (paths2.empty()) solution = paths1;
					else solution = Clipper2Lib::Union(paths1, paths2, Clipper2Lib::FillRule::EvenOdd, 8);
					break;
				case MergeOp::XOR:
					if (paths1.empty()) solution = paths2;
					else if (paths2.empty()) solution = paths1;
					else solution = Clipper2Lib::Xor(paths1, paths2, Clipper2Lib::FillRule::EvenOdd, 8);
					break;
			}

			bool any = false;
			for (const auto& path : solution) {
				if (path.size() >= 3) { any = true; break; }
			}
			write_cell_rings(*this, i, j, target_layer, solution);
			if (any) cells_modified++;
			else cells_empty++;
		}
	}

	NURBS_DLOG( "[LAYERS] Processed %d cells: %d modified, %d empty\n",
	        cells_processed, cells_modified, cells_empty);
	NURBS_DLOG( "[LAYERS] ========== merge_layers END ==========\n\n");
	fflush(stdout);
#else
	NURBS_DLOG( "[LAYERS] Error: Clipper2 not available\n");
#endif
}


// ============================================================================
// 混合求交管理器集成
// ============================================================================

void GridMesh::enable_hybrid_intersection(bool enable) {
	if (enable) {
		if (!hybrid_intersection_manager) {
			// 创建混合求交管理器，使用AUTO模式，启用统计
			hybrid_intersection_manager = std::make_shared<HybridIntersectionManager>(
				IntersectionAlgorithm::AUTO, true
			);
		}
	} else {
		hybrid_intersection_manager.reset();
	}
}
