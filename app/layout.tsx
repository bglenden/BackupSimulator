import type { Metadata } from "next";
import { headers } from "next/headers";
import "./globals.css";

const title = "Backing Coach — Trailer backing practice";
const description =
  "Practice the geometry before you reach the campsite with a realistic, top-down trailer backing trainer.";

export async function generateMetadata(): Promise<Metadata> {
  const requestHeaders = await headers();
  const host = (
    requestHeaders.get("x-forwarded-host") ??
    requestHeaders.get("host") ??
    "localhost:3000"
  )
    .split(",")[0]
    .trim();
  const protocol = (
    requestHeaders.get("x-forwarded-proto") ??
    (host.startsWith("localhost") ? "http" : "https")
  )
    .split(",")[0]
    .trim();
  const siteUrl = `${protocol}://${host}`;
  const imageUrl = new URL("/og.png", siteUrl).toString();

  return {
    title,
    description,
    openGraph: {
      title,
      description,
      type: "website",
      url: siteUrl,
      images: [
        {
          url: imageUrl,
          width: 1200,
          height: 630,
          alt: "Backing Coach top-down trailer backing geometry",
        },
      ],
    },
    twitter: {
      card: "summary_large_image",
      title,
      description,
      images: [imageUrl],
    },
  };
}

export default function RootLayout({
  children,
}: Readonly<{
  children: React.ReactNode;
}>) {
  return (
    <html lang="en">
      <body>{children}</body>
    </html>
  );
}
