#!/bin/bash
#
# Export sources from a git tree (including SOME of the git submodules) and
# prepare it for a public release:
# - tar.gz, .zip: source code, with Unix / Windows line feeds.
# - gpg signature.
# - Creates SOURCE_DATE_EPOCH. Read https://reproducible-builds.org/docs/source-date-epoch/
# - Compiles the PDF guides (except with -s). See list in MRPT/doc/guide-list.txt
#
# JLBC, 2008-2021

set -e  # exit on error

APPEND_SNAPSHOT_NUM=0
APPEND_LINUX_DISTRO=""

while getopts "hsd:" OPTION
do
	case $OPTION in
		s)
			APPEND_SNAPSHOT_NUM=1
			;;
		d)
			APPEND_LINUX_DISTRO=$OPTARG
			;;
		h)
			echo "Usage: $0 [-d <DISTRIBUTION>] [-s]"
			echo " With:"
			echo "   - s: Appends a snapshot postfix to the tarball name, and skips the PDF guides."
			echo
			exit 0
			;;
		?)
			echo "Unknown command line argument!"
			exit 1
			;;
	esac
done

# Sets the bash variables:
# MRPT_VERSION_STR, MRPT_VER_MMP, MRPT_VER_MM, MRPT_VERSION_{MAJOR,MINOR,PATCH}
# The version is read from modules/mrpt_common/package.xml.
# --------------------------------
CUR_SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
source "$CUR_SCRIPT_DIR/parse_mrpt_version.sh"

if [ $APPEND_SNAPSHOT_NUM == "1" ];
then
	# Get snapshot version number:
	CUR_SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
	source "$CUR_SCRIPT_DIR/generate_snapshot_version.sh" # populate MRPT_SNAPSHOT_VERSION
	
	MRPT_VERSION_STR="${MRPT_VERSION_STR}~${MRPT_SNAPSHOT_VERSION}"
fi

if [ "$APPEND_LINUX_DISTRO" != "" ];
then
	MRPT_VERSION_STR="${MRPT_VERSION_STR}~${APPEND_LINUX_DISTRO}"
fi

MRPTSRC=$(pwd)
OUT_RELEASES_DIR="$HOME/mrpt_release"

OUT_DIR=$OUT_RELEASES_DIR/mrpt-${MRPT_VERSION_STR}

echo "=========== Generating MRPT release ${MRPT_VER_MMP} =================="
echo "MRPT_VERSION_STR   : ${MRPT_VERSION_STR}"
echo "OUT_DIR            : ${OUT_DIR}"
echo "============================================================"
echo

# Prepare output directory:
rm -fR "$OUT_RELEASES_DIR" || true
mkdir -p "${OUT_DIR}"

# Export / copy sources to target dir:
if [ -d "$MRPTSRC/.git" ];
then
	echo "> Exporting git source tree to ${OUT_DIR}"
	git archive --format=tar HEAD | tar -x -C "${OUT_DIR}"

	# Include external submodules. Each entry is "<path-relative-to-MRPTSRC>",
	# i.e. the actual on-disk submodule path, which is also where it must land
	# inside OUT_DIR (modules/* submodules moved there in MRPT 3.x; only
	# googletest and rplidar_sdk remain directly under 3rdparty/).
	#
	# Only submodules with no system/rosdep equivalent belong here: the rest
	# (nanoflann, zlib, simpleini, glfw, ...) are consumed via Debian build
	# dependencies and must NOT be shipped in the archive. The mrpt_imgui_vendor
	# ones are shipped because no distro packages ImGui's docking branch nor the
	# ImPlot master snapshot it requires. Cloudini (point map compression) is not
	# packaged by distros either (ROS builds use its cloudini_lib package).
	EXTERNAL_MODS="modules/mrpt_gui/3rdparty/nanogui modules/mrpt_gui/3rdparty/nanogui/ext/nanovg 3rdparty/googletest modules/mrpt_containers/3rdparty/libfyaml 3rdparty/rplidar_sdk modules/mrpt_imgui_vendor/3rdparty/imgui modules/mrpt_imgui_vendor/3rdparty/implot modules/mrpt_imgui_vendor/3rdparty/portable-file-dialogs modules/mrpt_imgui_vendor/3rdparty/IconFontCppHeaders modules/mrpt_maps/3rdparty/cloudini ${MRPT_PKG_EXPORTED_SUBMODULES}"
	for MOD in $EXTERNAL_MODS;
	do
		echo "> Exporting git submodule: ${MRPTSRC}/$MOD"
		cd "${MRPTSRC}/$MOD"
		git archive --format=tar HEAD | tar -x -C "${OUT_DIR}/$MOD"
	done

	# Of Cloudini, only its C++ library is built (no tools, tests or sample data):
	CLOUDINI_DIR="${OUT_DIR}/modules/mrpt_maps/3rdparty/cloudini"
	find "${CLOUDINI_DIR}" -mindepth 1 -maxdepth 1 ! -name cloudini_lib ! -name LICENSE ! -name README.md -exec rm -fr {} +
	for SUBDIR in samples tools test benchmarks; do
		rm -fr "${CLOUDINI_DIR}/cloudini_lib/${SUBDIR}"
	done

	cd "${MRPTSRC}"

	# Generate ./SOURCE_DATE_EPOCH with UNIX time_t
	SOURCE_DATE_EPOCH=$(git log -1 --pretty=%ct)
else
	echo "> Copying sources to ${OUT_DIR}"
	cp -R . "${OUT_DIR}"

	# Generate ./SOURCE_DATE_EPOCH with UNIX time_t
	SOURCE_DATE_EPOCH=$(date +%s)
fi

# See https://reproducible-builds.org/specs/source-date-epoch/
echo "$SOURCE_DATE_EPOCH" > "${OUT_DIR}/SOURCE_DATE_EPOCH"

# Compile guides now. Snapshots are only used to build distribution packages,
# which do not ship the guides, so LaTeX is not needed for them:
if [ $APPEND_SNAPSHOT_NUM == "1" ];
then
	echo "> Snapshot release: skipping LaTeX documents."
else
	LST_GUIDES=$(cat "$MRPTSRC/doc/guide-list.txt")
	echo "> Building LaTeX documents..."
	for guide in $LST_GUIDES; do
		echo ">  * Building $guide..."
		make -C "$MRPTSRC/doc/$guide/" > /tmp/mrpt_build_latex.log 2>&1
		cp "$MRPTSRC/doc/$guide/$guide.pdf" "${OUT_DIR}/doc/"
	done
fi

# Orig tarball:
echo "> Creating source tarball: mrpt-${MRPT_VERSION_STR}.tar.gz"
(cd "${OUT_RELEASES_DIR}" ; tar czf "mrpt-${MRPT_VERSION_STR}.tar.gz" "mrpt-${MRPT_VERSION_STR}" )

# Create .zip file with DOS line endings
echo "> Creating source zip in DOS format: mrpt-${MRPT_VERSION_STR}.zip"

( cd "${OUT_DIR}" ; bash scripts/all_files_change_format.sh todos )

zip "${OUT_RELEASES_DIR}/mrpt-${MRPT_VERSION_STR}.zip" -q -r "${OUT_DIR}"

# GPG signature:
gpg --armor --detach-sign "${OUT_RELEASES_DIR}/mrpt-${MRPT_VERSION_STR}.tar.gz"

rm -fr "${OUT_DIR}"

echo "=================================================================="
echo "                     Package files generated:"
echo "=================================================================="
( cd "${OUT_RELEASES_DIR}" ; find . )
echo "=================================================================="
echo "You should also do now: \"git clean -fd\" in the source code root"
