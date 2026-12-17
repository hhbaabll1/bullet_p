#include "three_path_fixture.h"

int main(int argc,char** argv)
{
	if (argc<2 || argc>3) return 2;
	return ThreePath::run(argv[1],nullptr,argc==3 ? argv[2] : nullptr) ? 0 : 1;
}
