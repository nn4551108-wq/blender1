//
//  GridMesh.h
//  PolyTest
//
//  Created by Jonathan deWerd on 6/20/14.
//  Copyright (c) 2014 a.b.c. All rights reserved.
//

#ifndef __PolyTest__GridMesh__
#define __PolyTest__GridMesh__

//#undef ENABLE_GLUT_DEMO

#include <iostream>
#include <vector>
#include <map>
#include <memory>
#if defined(ENABLE_GLUT_DEMO)
#include <GL/glew.h>
#include <GLFW/glfw3.h>
#endif

struct GridMesh;
class HybridIntersectionManager;

// Boolean operation algorithm selection
enum class BoolAlgorithm {
	ORIGINAL,           // Original implementation (deprecated, generates cross-cell polygons)
	CELL_BOUNDED,       // Algorithm 1: Cell-bounded tracing (only supports simple rectangles)
	PER_CELL_CLIPPER2,  // Algorithm 2: Per-cell Clipper2 (recommended, 100% test pass rate)
	POST_SPLIT          // Algorithm 3: Post-process split (currently uses Algorithm 2)
};

struct GridMeshIterator {
	GridMesh *gm;
	int cell,poly,last_cell;
	int operator*() {return poly;}
	int operator<(const GridMeshIterator& other) {return this->cell < other.cell;}
	int operator!=(const GridMeshIterator& other) {return this->cell != other.cell;}
	void next();
	bool done() {return !bool(poly);}
	GridMeshIterator(GridMesh *gm);
};

struct GridMeshCoord {
	float x,y;
	GridMeshCoord() {}
	GridMeshCoord(float x_, float y_, float z_) : x(x_), y(y_) {}
};

struct GridMeshVert {
	int coord_idx; // Index into coordinate array.
	int first, prev, next; // First,prev,next verts in the *same* polygon
	int next_poly;   // First vertex of the *next* polygon
	float alpha; // If this vertex came from an affine comb, this is the mixing factor
	bool is_intersection:1; // True if this vertex was added at an intersection
	bool is_interior:1;
	bool is_entry:1;
	bool is_used:1;
	bool is_pristine:1;
	bool owns_coords;
	char corner; // 1=左下、2=左上、3=右下、4=右上，0=不是角
	short tmp;
	int neighbor; // Corresp. vertex at same {x,y} in different polygon

	GridMeshVert();
};

struct IntersectingEdge {
	double x,y,alpha1;
	int e2; // e2 and v[e2].next make up the intersecting edge
	int cellidx; // index of cell along the
	IntersectingEdge(double x_, double y_, double a_, int v_, int ci_) : x(x_), y(y_), alpha1(a_), e2(v_), cellidx(ci_) {}
};


// 13
// 02
#define KNOWN_CORNER(i) (1<<((i)*2))
#define KNOWN_CORNER_EXTERIOR(i) (1<<((i)*2+1))
#define KNOWN_CORNER_LL (1<<0)
#define KNOWN_CORNER_LL_EXTERIOR (1<<1)
#define KNOWN_CORNER_UL (1<<2)
#define KNOWN_CORNER_UL_EXTERIOR (1<<3)
#define KNOWN_CORNER_LR (1<<4)
#define KNOWN_CORNER_LR_EXTERIOR (1<<5)
#define KNOWN_CORNER_UR (1<<6)
#define KNOWN_CORNER_UR_EXTERIOR (1<<7)
#define KNOWN_CORNER_ALL (KNOWN_CORNER_LL+KNOWN_CORNER_LR+KNOWN_CORNER_UL+KNOWN_CORNER_UR)
#define KNOWN_CORNER_NEXTX(kc) ((kc)>>4)
#define KNOWN_CORNER_NEXTY(kc) ((kc)>>2)&0x33
typedef unsigned char known_corner_t;

struct GridMesh {
	static float tolerance;

	// Iterate through polygons
	GridMeshIterator begin();

	// 3D coordinate storage (all trimming functions ignore the z coord)
	// coords[0] is defined to be invalid.
	// manually managed memory to avoid copy during handoff to C code
	GridMeshCoord *coords;
	int coords_len, coords_reserved_len;
	void coords_reserve(int new_reserved_len);
	void coords_import(GridMeshCoord *c, int len); // Transfers ownership to this
	GridMeshCoord *coords_export(int *len); // Transfers ownership to the caller

	// Permit usage of blender's memory management system
	void* (*mallocN)(size_t sz, const char *name);
	void* (*reallocN)(void *old, size_t sz, const char *name);

	// Vertex storage. Example: "int prev" in a GridMeshVert refers to
	// (GridMeshVert*)v[prev]. v[0] is defined to be invalid and filled with
	// the telltale location (-1234,-1234)
	std::vector<GridMeshVert> v;
	// Interior/Exterior calls are cheap at grid points due to information
	// from the raster process. If i<ie_grid.size() (i.e. if i is a coord_idx of
	// a grid point) then the grid position coords[i] corresponds to
	//    ie_grid[i]
	//    ie_isect_right[i]  <-> odd # intersections of edge right of ie_grid[i]
	//    ie_isect_up[i]     <-> odd # intersections of edge above ie_grid[i]
	std::vector<bool> ie_grid;
	std::vector<bool> ie_isect_right;
	std::vector<bool> ie_isect_up;
	void ie_print_grid(int num);

	double llx, lly, urx, ury; // Coordinates of lower left and upper right grid corners
	double dx, dy; // Width of a cell in the x, y directions
	double inv_dx, inv_dy; // 1/(width of a cell), 1/(height of a cell)
	int nx, ny; // Number of cells in the x and y directions

	// Blender NURBS trim caller stores the tessellation resolution and the DNA
	// trim type here. The boolean itself does not read them.
	// last_trim_type: 0=unknown, 1=INTERIOR(SUB), 2=EXTERIOR(AND), 3=ISLAND
	int totu, totv;
	int last_trim_type;
	int render_trim_type;
	bool sticky_is_sub;

	// Multi-layer system for flexible boolean operations
	// Each cell can have multiple layers, each representing a different clipped polygon
	struct CellLayers {
		std::vector<int> layers;  // Each element is the first vertex index of a polygon in that layer
		CellLayers() {}
	};
	std::vector<CellLayers> cell_layers;  // nx * ny cells, each with multiple layers
	int active_layer;  // Currently active layer for rendering and operations (0 = original grid)

	// Layer management
	void init_layers();  // Initialize layer system
	void set_active_layer(int layer);  // Set which layer to render/operate on
	int get_active_layer() const { return active_layer; }
	int get_num_layers() const;  // Get maximum number of layers across all cells
	void clear_layer(int layer);  // Clear a specific layer
	int get_layer_poly(int cell_i, int cell_j, int layer);  // Get polygon for a specific cell and layer
	void set_layer_poly(int cell_i, int cell_j, int layer, int poly);  // Set polygon for a specific cell and layer

	GridMesh();
	void set_ll_ur(double lowerleft_x, double lowerleft_y,
				   double upperright_x, double upperright_y);
	void init_grid(int num_x_cells, int num_y_cells);
	~GridMesh();

	// Coordinate utilities
	int gridpt_for_cell(int x, int y) {return (0<=x&&x<=nx&&0<=y&&y<=ny)? 1+(y*(nx+1)+x) : 0;}
	std::pair<int,int> cell_for_vert(int vert);
	std::pair<float,float> cell_ll_corner(int x, int y) {return std::make_pair(llx+x*dx,lly+y*dy);}

	// Record & Debug Dump
	std::vector<int> *recorded_AND, *recorded_SUB;
	void begin_recording();
	void dump_recording(); // Dumps the trim setup to stdout for copy/paste into tests/interactive/nurbs_trimtess.cpp
	void dump_poly(int poly);

	// Tracks how many AND calls have been applied on this GridMesh instance
	int and_call_index;

	// Vert manipulation
	int vert_new();
	int vert_new(int prev, int next); // Make a new vert in the middle of an existing poly
	int vert_dup(int vert);
	void vert_set_coord(int vert, double x, double y, double z);
	void vert_get_coord(int vert, double* xyz);
	int vert_id(GridMeshVert *vert) {return vert?int(vert-&v[0]):0;}
	int vert_neighbor_on_poly(int vert, int poly);
	void vert_add_neighbor(int vert, int new_neighbor);

	// Poly manipulation
	int poly_new(const float* packed_coords, int len);
	int poly_for_cell(int x, int y) {return (0<=x&&x<nx&&0<=y&&y<ny)? 1+4*(y*nx+x) : 0;}
	int poly_for_cell(float x, float y);
	int poly_for_cell_layer(int x, int y, int layer);  // Get polygon for cell at specific layer
	int grid_nx() const { return nx; }
	int grid_ny() const { return ny; }
	int poly_first_vert(int anyvert);
	int poly_last_vert(int anyvert);
	int poly_next(int anyvert);
	int poly_vert_at(int anyvert, float x, float y);
	int poly_num_edges(int poly);
	int poly_last(int poly);
	bool poly_is_cyclic(int poly);
	void poly_set_cyclic(int poly, bool cyclic);
	void poly_set_interior(int poly, bool interior);
	void poly_grid_BB(int poly, int *bb);  // int bb[] = {minx,maxx,miny,maxy}
	void poly_translate(int poly, double x, double y);
	double poly_signed_area(int poly); // ccw is positive
	void poly_flip_winding_direction(int poly);

	// Trimming
	bool point_in_polygon(double x, double y, int poly);
	std::vector<IntersectingEdge> edge_poly_intersections(int e1, int p);
	std::vector<IntersectingEdge> edge_poly_intersections(double ax, double ay, double bx, double by, int p);

	// 混合求交管理器（可选，用于提高鲁棒性）
	std::shared_ptr<HybridIntersectionManager> hybrid_intersection_manager;
	void enable_hybrid_intersection(bool enable = true);
	bool is_hybrid_intersection_enabled() const { return hybrid_intersection_manager != nullptr; }

	// 检测顶点重合（poly2的顶点在grid边界上，或grid顶点在poly2边上）
	bool has_vertex_coincidence(int poly2);
	int insert_vert(int poly1left,
					int poly1right,
					int poly2left,
					int poly2right,
					double x1, double y1
					);
	void find_cell_line_intersections(double x0, double y0, double x1, double y1,
									  std::vector<std::pair<int,int> > *bottom_edges,
									  std::vector<std::pair<int,int> > *left_edges,
									  std::vector<std::pair<int,int> > *integer_cells);
	void punch_hole(int exterior, int hole);

	/********************  Booleans ********************/
	// High level
	void bool_AND(int poly2, BoolAlgorithm algo = BoolAlgorithm::PER_CELL_CLIPPER2); // Main interface with algorithm selection
	void bool_AND_original(int poly2);          // Original implementation (deprecated)
	void bool_AND_cell_bounded(int poly2);      // Algorithm 1: Cell-bounded tracing (simple rectangles only)
	void bool_AND_per_cell_clipper2(int poly2); // Algorithm 2: Per-cell Clipper2 (recommended, 100% pass rate)
	void bool_AND_post_split(int poly2);        // Algorithm 3: Post-process split (currently uses Algorithm 2)

	// Layer-based boolean operations (new multi-layer system)
	// These operations work on layers instead of modifying layer 0 directly
	void bool_AND_to_layer(int poly2, int target_layer, BoolAlgorithm algo = BoolAlgorithm::PER_CELL_CLIPPER2);
	void bool_SUB_to_layer(int poly2, int target_layer, BoolAlgorithm algo = BoolAlgorithm::PER_CELL_CLIPPER2);

	// Layer merge operations
	enum class MergeOp { AND, SUB, OR, XOR };
	void merge_layers(int layer1, int layer2, int target_layer, MergeOp op);

	void bool_SUB(int poly2, BoolAlgorithm algo = BoolAlgorithm::PER_CELL_CLIPPER2); // Main interface with algorithm selection
	void bool_SUB_original(int poly2);          // Original implementation (uses Greiner-Hormann trim_to_odd)
	void bool_SUB_cell_bounded(int poly2);      // Algorithm 1: Cell-bounded tracing (simple rectangles only)
	void bool_SUB_per_cell_clipper2(int poly2); // Algorithm 2: Per-cell Clipper2 (recommended, 100% pass rate)
	void bool_SUB_post_split(int poly2);        // Algorithm 3: Post-process split (currently uses Algorithm 2)
	// Low level boolean support algorithms
	// Step 0: add polygon to grid cells
	void add_poly_to_grid_cells(int poly);
	// Step 1: insert verts at intersections
	void insert_vert_poly_gridmesh(int poly,
								   int *verts_added=NULL,
								   int *edges_intersected=NULL);
	// Step 2: find mutual entry/exit points
	void label_interior_AND(int poly2, bool invert_poly2=false, int *bb=NULL);
	void label_interior_SUB(int poly2, int *bb=NULL);
	void label_exterior_cells(int poly, bool interior_lbl, int* bb=NULL);
	known_corner_t label_interior_cell(int cell, int poly2, bool bool_SUB, known_corner_t kin);
	void label_interior_freepoly(int poly);
	void validate_scene3_labeling(int poly2);  // Auto-validation for Scene 3

        // Debug: optional clip-rectangle gating (for Scene 3 automation without 'O')
        bool debug_clip_enabled;
        double debug_clip_minx, debug_clip_miny, debug_clip_maxx, debug_clip_maxy;
        void set_debug_clip_rect(double minx, double miny, double maxx, double maxy);
        void clear_debug_clip_rect();

        // Testing: comprehensive validation
        void run_comprehensive_tests(int poly2, double clip_minx, double clip_miny,
                                    double clip_maxx, double clip_maxy, bool is_SUB);

        // Testing: validate Scene 3 operations (T/K/O)
        void validate_scene3_operation(const char* op_name, int poly2,
                                      double clip_minx, double clip_miny,
                                      double clip_maxx, double clip_maxy,
                                      bool is_SUB);

        // Diagnostic: detailed cell-by-cell analysis
        void diagnose_all_cells(const char* op_name, int poly2,
                               double clip_minx, double clip_miny,
                               double clip_maxx, double clip_maxy,
                               bool is_SUB);

	// Step 3: perform the actual trim
	void trim_to_odd(BoolAlgorithm algo = BoolAlgorithm::PER_CELL_CLIPPER2, int *bb=NULL); // Main interface with algorithm selection
	void trim_to_odd_original(int *bb=NULL);        // Original Greiner-Hormann tracing (can cross cells)
	void trim_to_odd_cell_bounded(int *bb=NULL);    // Algorithm 1: trace restricted to a single cell
	void trim_to_odd_per_cell_clipper2(int *bb=NULL); // Algorithm 2: Per-cell Clipper2 (recommended, 100% pass rate)
	void trim_to_odd_post_split(int *bb=NULL);      // Algorithm 3: Post-process split (currently uses Algorithm 2)
	void trim_to_odd(int poly); // Trim one grid poly, leaving behind parts w/odd winding# in .next_poly linked list (Greiner-Hormann)

	// Simplified trim_to_odd that only keeps is_interior=1 vertices
	void trim_to_odd_simple(int *bb=NULL);

	// Internal state for trim_to_odd variants
	bool trim_cell_bounded_mode;
	int  trim_cell_i;
	int  trim_cell_j;

	// State for Clipper2-based trim_to_odd
	enum class TrimOperation { NONE, AND, SUB };
	TrimOperation pending_trim_operation;
	int pending_trim_poly;

#if defined(ENABLE_GLUT_DEMO)
	// Draw
	void poly_center(int poly, float* cx, float* cy);
	void poly_draw(int poly, float shrinkby, int maxedges);
#endif
};

// Backend
void find_integer_cell_line_intersections(double x0, double y0, double x1, double y1,
										  std::vector<std::pair<int,int> > *bottom_edges,
										  std::vector<std::pair<int,int> > *left_edges,
										  std::vector<std::pair<int,int> > *integer_cells);

int line_line_intersection(double ax, double ay, // Line 1, vert 1 A
						   double bx, double by, // Line 1, vert 2 B
						   double cx, double cy, // Line 2, vert 1 C
						   double dx, double dy, // Line 2, vert 2 D
						   double *ix, double *iy, // Intersection point
						   double *alpha1
						   );


#endif
