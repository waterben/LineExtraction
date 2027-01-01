//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_polygon.cpp
/// @brief Unit tests for polygon geometry.
// Polygon tests: edges, convexity, transforms

#include <geometry/polygon.hpp>

#include <gtest/gtest.h>

using P2f = lsfm::Vec2<float>;
using Poly = lsfm::Polygon<float>;

TEST(PolygonTest, EdgesAndConvexity) {
  Poly poly;
  poly.push_back(P2f(0, 0));
  poly.push_back(P2f(1, 0));
  poly.push_back(P2f(1, 1));
  poly.push_back(P2f(0, 1));

  auto edges = poly.edges();
  ASSERT_EQ(edges.size(), 4u);
  EXPECT_TRUE(poly.isConvex());

  // Manual world vertices = local + pivot (pivot is 0,0 here)
  ASSERT_EQ(poly.verticies().size(), 4u);
  EXPECT_NEAR(poly.verticies()[2].x(), 1.f, 1e-6f);
  EXPECT_NEAR(poly.verticies()[2].y(), 1.f, 1e-6f);
}

TEST(PolygonTest, TranslateRotateScale) {
  Poly poly(P2f(0, 0));
  poly.push_back(P2f(1, 0));
  poly.push_back(P2f(0, 1));
  // translate pivot; world position equals local + pivot
  poly.translate(P2f(2, 3));
  auto pv = poly.piviot();
  auto v0w = poly.verticies()[0] + pv;
  EXPECT_NEAR(v0w.x(), 1.f + 2.f, 1e-6f);
  EXPECT_NEAR(v0w.y(), 0.f + 3.f, 1e-6f);

  // rotate 90 deg around pivot (2,3)
  poly.rotate(static_cast<float>(3.14159265358979323846 / 2));
  auto verts = poly.verticies();
  // Original local point (1,0)-> after 90deg becomes (0,1)
  // So world is pivot + (0,1)
  EXPECT_NEAR((verts[0] + pv).x(), 2.f + 0.f, 1e-5f);
  EXPECT_NEAR((verts[0] + pv).y(), 3.f + 1.f, 1e-5f);

  // scale by 2 around pivot
  poly.scale(2.f);
  verts = poly.verticies();
  pv = poly.piviot();
  EXPECT_NEAR((verts[0] + pv).x(), 2.f + 0.f * 2.f, 1e-5f);
  EXPECT_NEAR((verts[0] + pv).y(), 3.f + 1.f * 2.f, 1e-5f);
}

TEST(PolygonTest, WorldVerticesAndEdgesAreOffsetByThePivot) {
  Poly polygon(P2f(10.f, 20.f));
  polygon.push_back(P2f(0.f, 0.f));
  polygon.push_back(P2f(4.f, 0.f));
  polygon.push_back(P2f(0.f, 3.f));
  const Poly& view = polygon;

  const auto vertices = view.wolrdVerticies();
  ASSERT_EQ(vertices.size(), 3u);
  EXPECT_FLOAT_EQ(vertices[1].x(), 14.f);
  EXPECT_FLOAT_EQ(vertices[1].y(), 20.f);
  const auto edges = view.worldEdges();
  ASSERT_EQ(edges.size(), 3u);
  EXPECT_FLOAT_EQ(edges[2].startPoint().x(), 10.f);
  EXPECT_FLOAT_EQ(edges[2].startPoint().y(), 23.f);

  polygon.clear();
  EXPECT_TRUE(polygon.empty());
}
