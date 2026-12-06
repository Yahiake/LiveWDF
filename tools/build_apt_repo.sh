#!/bin/sh
# Builds a signed apt repo (suite stable, component main) in $2 from the debs in $1, signed with the secret key in the current gpg keyring.
set -eu
mkdir -p "$2/pool/main"
cp "$1"/*.deb "$2/pool/main/"
dpkg-name -o "$2"/pool/main/*.deb
cd "$2"
for arch in amd64 arm64 armhf; do
  mkdir -p dists/stable/main/binary-$arch
  apt-ftparchive --arch $arch packages pool > dists/stable/main/binary-$arch/Packages
  gzip -9kf dists/stable/main/binary-$arch/Packages
done
apt-ftparchive -o APT::FTPArchive::Release::Suite=stable -o APT::FTPArchive::Release::Codename=stable \
  -o APT::FTPArchive::Release::Components=main -o "APT::FTPArchive::Release::Architectures=amd64 arm64 armhf" \
  release dists/stable > Release
mv Release dists/stable/Release
gpg --batch --yes --clearsign -o dists/stable/InRelease dists/stable/Release
gpg --batch --yes -abs -o dists/stable/Release.gpg dists/stable/Release
gpg --export > livewdf-archive-keyring.gpg
